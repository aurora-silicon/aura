/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * Internal display handoff, for SoCs whose internal DCP iBoot leaves running.
 *
 * iBoot starts the internal DCP, lights the panel and leaves the coprocessor running. aura does
 * not restart, reconfigure or stop it here (display.c refuses its own DCP modeset path on T6030).
 * This file only describes the state iBoot left, for the next stage. Everything that differs
 * between SoCs (addresses, firmware image, boards, device-tree names, which steps run) is in
 * struct dcp_soc.
 *
 * T6030 (M3 Pro), always, on every boot and for every kernel:
 *  - Reserve (no-map, by physical address only) the __OS_LOG buffers of dcp, dcpext0 and
 *    dcpext1. iBoot places them in RAM that is otherwise handed to the OS, and the running
 *    coprocessors keep writing to them. They are not DART addresses: their "remap" repeats the
 *    physical address, which falls inside the DCP's own framebuffer mapping, so they get no
 *    iommu-addresses.
 *  - Log the DCP CPU state and the dart-dcp and dart-disp0 PROTECT registers, then lock dart-dcp
 *    (as dt_set_display() already does for dart-disp0), so that an OS DART driver cannot reset
 *    the page tables the running DCP uses.
 *  - Walk the dart-dcp SID 5 and dart-disp0 SID 0 / SID 4 page tables, read only, and check every
 *    mapping against the ADT firmware segments. Unarmed this is a dry run: the result is only
 *    logged.
 *
 * T6030 armed (boot.bin config line chosen.aurora,t6030-dcp=1), and only if every check below
 * passes:
 *  - one /reserved-memory node (no-map) per iop-dcp-nub segment, with iommu-addresses for exactly
 *    the mappings found in the page tables (SID 5 for dcp, SID 0 for the display, SID 4 for the
 *    piodma child), in the 1 TiB alias form of the DARTs' apple,dma-range;
 *  - memory-region(-names) on dcp, display and piodma, apple,firmware-uuid/-version/-compat on
 *    dcp;
 *  - the marker apple,t6030-handoff = <1> on dcp, display and piodma.
 *  The display nodes stay "disabled": the shared boot.bin DTB also boots kernels that cannot adopt
 *  locked DARTs, so only a kernel that knows the marker may enable them.
 *
 * T6030 external display processors, dcpext0 and, if the ADT and the device tree have it,
 * dcpext1 (see dcpext6_insts[]): with chosen aurora,t6030-dcpext=1 and the panel handoff
 * published, each processor's firmware memory (apple,t6030-dcpext-memory-ready); with chosen
 * aurora,t6030-dispext=1, that memory plus its empty, locked display DART and a scanout child
 * (apple,t6030-dispext-handoff).
 *
 * T8122 (M3): the __OS_LOG reservations on every boot (oslog_always), and nothing else unless the
 * boot.bin config line chosen.aurora,t8122-dcp=1 is set. Armed, it does a dry run: the ADT values a
 * T8122 handoff and device tree need are logged (including every clock-gate and power-gate of the
 * display nodes resolved through the ADT's PMGR table, the panel properties and the PMP nub's
 * values), the __OS_LOG buffers are reserved, and the DCP state and page tables are read and
 * checked as on T6030, with addresses, firmware segments and DART windows taken from the ADT
 * instead of fixed values. The display power state is taken from the ADT too: the power state
 * registers the clock-gates of /arm-io/dcp resolve to (a virtual device by its nearest real
 * parents). The DCP and its DARTs are only read while all of them are on.
 *
 * T8122 armed now pins the DCP image the J613/J615 iBoot loads and leaves running (the
 * iop-dcp-nub uuid below), so the same generalised handoff publishes for the Air as for T6030:
 * with every check passing it locks dart-dcp, reserves the firmware segments, adds the
 * iommu-addresses from the live page tables, and sets memory-region(-names),
 * apple,firmware-uuid/-version/-compat and the marker apple,t8122-handoff on dcp, display and
 * piodma. Everything (addresses, segments, DART windows, the display power state) is read from
 * the live ADT at boot, nothing is fixed from a capture. Fail-safe: if the running image's uuid
 * is not the pinned one, the display power domain is not on, or a page-table walk maps outside
 * the firmware segments, it publishes nothing and the Mac boots on the framebuffer. The display
 * nodes stay "disabled": only a kernel that sees apple,t8122-handoff may enable them, and a T8122
 * kernel device tree without display nodes is normal. No T8122 PMP is handed off here.
 *
 * T6031 (M3 Max, every board whose ADT describes the display block; a T6034 has its own profile,
 * below): the T8122 handoff with T6031 values, armed by chosen.aurora,t6031-dcp=1, as on T6030 and
 * T8122.
 * dt_set_m3_defaults() (kboot.c) sets it on J514C and J516C unless a config line set it.
 * The kernel decides whether to take the display over (a kernel
 * may leave that to its command line), so the handoff must be harmless when ignored: the nodes
 * stay disabled and only the marker and the memory description are added. On every boot, armed or
 * not, the __OS_LOG buffers of dcp and dcpext0..3, taken from the ADT, are reserved. Armed, the
 * DCP, DART and display power state are read and checked as on T8122, against the T6031 addresses
 * (the display block sits at 0x3_8400_0000), and only with every check passing is dart-dcp locked
 * and the handoff published with marker apple,t6031-handoff. The DCP image is not pinned here:
 * apple,firmware-uuid is the running image's ADT uuid, and the kernel's board record decides
 * whether it knows that image. No ADT description is logged (the ADT reaches Linux whole, and the
 * log ring is 16K); the DART stream registers are.
 *
 * T6034 (M3 Max with the 30-core GPU, every board: J514M, J516M): the T6031 handoff with every
 * address, DVA window and segment from the ADT, no board list, armed by chosen.aurora,t6034-dcp=1
 * (a dt_set_m3_defaults() default). On 27.2 the image is the T6031's, and so are the marker and the
 * device tree nodes. The 14.7 row pins the DCP image measured on a J514M and publishes with marker
 * apple,t6034-handoff on apple,t6034-dcp / apple,t6034-display-subsystem nodes.
 *
 * T6041 display block of the M4 Pro (chip T6040) and of the M4 Max (chip T6041, the same block at
 * the same addresses), with the desktop 26.6.2 DCP firmware: the T6031 handoff with T6041 values.
 * There is no /chosen opt-in and no board list: the handoff is attempted on every T6040 and T6041
 * boot whose ADT describes the display block (/arm-io/dcp, its iop-dcp-nub and /arm-io/disp0),
 * whose OS firmware matches the known profile, and whose device tree describes the T6041 display
 * block (aliases dcp and disp0, compatible apple,t6041-dcp and apple,display-subsystem). A board
 * whose ADT disp0 is "external" has no panel and gets the external-only path (t6041_headless()).
 * Anything else gets nothing at all: no __OS_LOG reservation, no register access, no DT edit. On a
 * supported boot the __OS_LOG reservation and every check below run as on T6031, and the handoff is
 * published only if all of them pass. The DCP maps through dart-dcp SID 23 and the display and its
 * piodma through dart-disp0 SIDs 0 and 16, of 32 streams each, so these SIDs are per SoC (struct
 * dcp_soc .sids). Marker apple,t6041-handoff; the nodes stay disabled. On either chip running macOS
 * 27.2 (26B123) or 27.2.1 (26B131), the block's 27.2 firmware rows pin the DCP image on dcp and
 * dcpext, publish the /arm-io/disp0 firmware clocks on dcp, and publish empty apple,clock-ids on
 * dcpext.
 *
 * External display processors the ADT describes (dt_set_dcpext_handoff(), called by kboot.c's
 * T8132 path after its internal M4 DCP handoff): no board, chip or OS release is tested. A device
 * tree node of a known block (dcpext_blocks[], by compatible) is matched to the ADT processor at
 * its address, its firmware DART stream and window and its display pipe come from the ADT and
 * are checked against the device tree, and the image it runs must be the internal DCP's and share
 * its __TEXT; its firmware must be one the OS gives clocks (the internal handoff's decision; any
 * other keeps kboot.c's firmware-ready path). Each processor is its own transaction and gets its
 * firmware memory, apple,firmware-uuid/-version/-compat and its pipe's firmware clocks. Only beside
 * a complete internal handoff (the processors keep their status) or on a board with no panel (the
 * processors must be disabled, and the display subsystem is enabled for them). Each processor
 * must be powered and its firmware DART stream locked, read only (guarded) through the ADT.
 * Built into the ESP Stage 2 only (ESP_STAGE2); Stage 1 keeps the firmware-ready path.
 *
 * T6050 (M5 Pro/Max): the __OS_LOG buffers of every running display coprocessor are reserved on
 * every boot. When the device tree describes the internal display (aliases dcp and disp0, all its
 * nodes disabled) and every check in t6050_handoff() passes, that handoff is published and those
 * nodes are enabled; otherwise they are left disabled. A tree may instead describe the internal
 * display by address, with its firmware clocks and bandwidth scratch prewired (the J716c's): the
 * same handoff checks those against the ADT instead of adding them. A board without a panel (the
 * J775D, Mac Studio, M5 Ultra), whose display subsystem scans out through one external engine's
 * display DART: t6050_headless_handoff() hands its external engines over with the display
 * subsystem. The ESP Stage 2 also hands off the external engines beside a panel the device tree
 * enables itself (t6050_adopted()) and pins the images whose DCP ABI is not the OS firmware's.
 *
 * Fail-soft: dt_set_display_handoff() always returns 0; a failed check is logged and changes
 * nothing. Transactional: DT edits are made on a scratch copy that replaces the DT only if every
 * step succeeded. The __OS_LOG reservations and the armed handoff are separate transactions.
 */

#include "kboot.h"
#include "adt.h"
#include "exception.h"
#include "firmware.h"
#include "kboot_display_routes.h"
#include "malloc.h"
#include "mcc.h"
#include "pmgr.h"
#include "soc.h"
#include "string.h"
#include "t8122_25g83.h"
#include "utils.h"
#include "xnuboot.h"

#include "libfdt/libfdt.h"

#define dlog(fmt, ...) printf("DCP: %s: " fmt, dcp6.soc->name, ##__VA_ARGS__)
/*
 * Routine details of a handoff that went as expected (registers, segments, mappings). They
 * are printed only in DEBUG builds: on a boot console they cost about a second.
 */
#define dlog_debug(fmt, ...) dprintf("DCP: %s: " fmt, dcp6.soc->name, ##__VA_ARGS__)

#define bail(...)                                                                                  \
    do {                                                                                           \
        dlog(__VA_ARGS__);                                                                         \
        return -1;                                                                                 \
    } while (0)

/* T6030 firmware image the handoff is written for (iop-dcp-nub uuid, the 14.x DCP interface) */
#define DCP6_UUID "DDF38191-93B3-324A-BC8F-643006F5AC82"

/* T8122 (J613/J615) DCP image iBoot loads and leaves running (iop-dcp-nub uuid, 14.7 interface) */
#define DCP8_UUID "90F849E1-B422-367E-B389-50246F8DEC47"

/* T6030 J516S/J514S runtime ADT (arm-io ranges applied); checked against the ADT first */
#define DCP6_DART_VM_BASE 0x10000000000UL /* DARTs' DVA alias: 1 TiB + 36-bit DVA */
#define DCP6_DART_VM_SIZE 0x1000000000UL

#define DCP6_SID_DCP    5
#define DCP6_SID_DISP   0
#define DCP6_SID_PIODMA 4

#define ASC_CPU_CONTROL     0x44
#define ASC_CPU_STATUS      0x48
#define ASC_CPU_CONTROL_RUN BIT(4)

#define PMGR_AUTO_ENABLE BIT(28)
#define PMGR_PS_ACTUAL   GENMASK(7, 4)
#define PMGR_PS_TARGET   GENMASK(3, 0)

#define DART_T8110_PROTECT          0x200
#define DART_T8110_PROTECT_TTBR_TCR BIT(0)
#define DART_T8110_TCR(sid)         (0x1000 + 4 * (sid))
#define DART_T8110_TCR_TRANSLATE    BIT(0)
#define DART_T8110_TCR_BYPASS_DART  BIT(1)
#define DART_T8110_TCR_BYPASS_DAPF  BIT(2)
#define DART_T8110_TCR_FOUR_LEVEL   BIT(3)
#define DART_T8110_TTBR(sid)        (0x1400 + 4 * (sid))
#define DART_T8110_TTBR_VALID       BIT(0)
#define DART_T8110_TTBR_ADDR        GENMASK(29, 2)
#define DART_T8110_TTBR_SHIFT       14
#define DART_T8110_STREAMS          16 /* T6030, T8122, T6031 */
#define DART_T8110_PARAMS4          0xc
#define DART_T8110_PARAMS4_NUM_SIDS GENMASK(8, 0)
#define DART_T8110_TCR_REMAP_EN     BIT(7)
#define DART_T8110_ENABLE_STREAMS   0xc00
#define DART_T8110_STREAMS_REG_MAX  256 /* TCR(sid) and TTBR(sid) are 0x400 apart */
#define DART_STREAMS_MAX            32

/* Two-level tables of 16K pages cover the 36-bit DVA space: 2048 x 32 MiB, 2048 x 16 KiB */
#define DART_PTE_VALID   BIT(0)
#define DART_PTE_ADDR    GENMASK(39, 10)
#define DART_PTE_SHIFT   4
#define DART_PAGE        SZ_16K
#define DART_ENTRIES     2048
#define DART_L1_SHIFT    25
#define DART_L2_SHIFT    14
#define DART_DVA_MASK    ((1UL << 36) - 1)
#define DART_PT_MAX_SIZE SZ_1M

#define DCP6_SEGS_MAX     12
#define DCP6_SEG_MAX_SIZE (256 * SZ_1M)
#define DCP6_OSLOG_MAX    SZ_1M
#define DCP6_MAX_RUNS     16
#define DCP6_NAME_LEN     48
#define DCP6_DEF_LEN      16
#define DCP6_NUBS_MAX     10
#define DCP6_NUB          "/arm-io/dcp/iop-dcp-nub"
#define DCP6_PS_MAX       8   /* power states (or parents) followed per ADT gate list */
#define DCP6_GATE_DEPTH   8   /* PMGR parent levels followed */
#define DCP6_GATES_MAX    32  /* entries per clock-gates/power-gates list */
#define DCP6_VALUE_MAX    64  /* longest panel/dcp property value printed */
#define DCP6_PMP_VALUE    16  /* longest iop-pmp-nub property value printed */
#define DCP_CLOCK_ID_BASE 256 /* /arm-io clock-frequencies index 0 */
#define DCP6_CLOCKS_MAX   4

#define SEG_FLAGS_DATA  0
#define SEG_FLAGS_TEXT  1
#define SEG_FLAGS_HEAP  2
#define SEG_FLAGS_OSLOG 0xa

/* Segment indices used by the external display handoffs. */
enum { SEG_TEXT, SEG_DATA, SEG_OSLOG, SEG_3 };

struct dcp6_seg_def {
    int region_id;
    const char *node;   /* /reserved-memory node name, before the unit address */
    const char *name;   /* memory-region-names entry */
    const char *compat; /* compatible of the reserved-memory node, or NULL */
};

#define DCP6_OSLOG_NODE "dcp-oslog"
#define DCP6_OSLOG_PROP "apple,dcp-os-log"
/* (address, size) of each __OS_LOG buffer found on the loaded file part of aura */
#define DCP6_OVERLAP_PROP "aurora,aura-oslog-overlap"

/* Owners of the nubs whose __OS_LOG is reserved: /arm-io/<owner>/iop-<owner>-nub */
static const char *const dcp6_nubs_t6030[] = {"dcp", "dcpext0", "dcpext1"};

/* One OS firmware release's DCP contract when an SoC supports more than one */
struct dcp_fw {
    u32 os_fw;
    const char *os_fw_name;
    const char *uuid;       /* pinned DCP firmware image, or NULL with any_uuid */
    bool any_uuid;          /* no image pinned: the running image's ADT uuid is published */
    bool disp0_clocks;      /* publish /arm-io/disp0 clocks on dcp and uuid + clock-ids on dcpext */
    bool dispext_resources; /* external v27 needs the display windows and firmware clocks */
};

/* One SoC's internal display handoff */
struct dcp_soc {
    const char *name;          /* log prefix */
    u32 chip;                  /* chip_id */
    const char *compat;        /* root compatible of the device trees this entry serves */
    const char *const *boards; /* root compatibles the handoff is written for, NULL-terminated;
                                  NULL: every board of the SoC, admitted by the ADT checks */
    const char *boards_desc;
    const char *dcp_compat;
    const char *disp_compat;
    const char *marker; /* set to <1> on dcp, display and piodma by the handoff */
    const char *optin;  /* /chosen property: the boot.bin config line chosen.<optin>=1 arms;
                           NULL: none, the chip, board, firmware and device tree gates decide */
    bool always;        /* reserve, lock and check on every boot, not only when armed; otherwise
                           dart-dcp is only locked by a handoff whose checks have all passed */
    bool oslog_always;  /* reserve the __OS_LOG buffers on every boot, even when not armed */
    bool describe;      /* log the ADT values the handoff and the device tree need */
    bool adt_psreg;     /* the display power state is what /arm-io/dcp's ADT clock-gates name */
    bool fw25;          /* exact J613 25G83 profile */
    bool ext;           /* dcpextN memory and dispextN DART handoffs (see dcpext6_socs[]) */
    bool chip_gate;     /* nothing at all unless chip_id is .chip and the ADT describes the
                           display block (dcp6_adt_describes()) */
    bool any_uuid;      /* no image pinned: the running image's ADT uuid is published */
    bool log_streams;   /* log the DART stream registers, without the ADT description */
    bool sids;          /* the stream IDs and stream count below; otherwise SIDs 5/0/4 of 16 */
    bool t6050;         /* the T6050 path below, not the two-level table handoff */
    u8 sid_dcp, sid_disp, sid_piodma, streams;
    const char *uuid; /* DCP firmware image; NULL: none pinned, dry run only (unless any_uuid) */
    u32 os_fw;        /* enum fw_version the kernel's DCP interface is written for */
    const char *os_fw_name;
    const struct dcp_fw *fws; /* per-OS-firmware rows, or NULL to use os_fw/uuid/any_uuid */
    int nfws;
    /* Nonzero: the ADT must say the same. Zero: taken from the ADT. */
    u64 coproc, dart_dcp, dart_disp;
    u64 vm_base, vm_size;    /* both DARTs' DVA window (vm-base, vm-size, apple,dma-range) */
    u64 pmgr_disp_cpu;       /* display CPU power state register (with adt_psreg: compared only) */
    const char *const *nubs; /* owners whose __OS_LOG is reserved, or NULL: every dcp/dcpextN */
    int nnubs;
};

static const char *const dcp_boards_t6030[] = {"apple,j516s", "apple,j514s", NULL};

/* T6030 (M3 Pro J514s/J516s) DCP images by OS: the 14.7 native image and the 27.2 image. */
static const struct dcp_fw dcp_fws_t6030[] = {
    {.os_fw = V14_7, .os_fw_name = "14.7", .uuid = DCP6_UUID},
    {.os_fw = V27_2,
     .os_fw_name = "27.2",
     .uuid = "94D7C96F-63F6-3D8A-B208-B3D8E2D3621E",
     .dispext_resources = true},
};

static const struct dcp_soc dcp_soc_t6030 = {
    .name = "T6030",
    .chip = T6030,
    .compat = "apple,t6030",
    .boards = dcp_boards_t6030,
    .boards_desc = "J516S/J514S",
    .dcp_compat = "apple,t6030-dcp",
    .disp_compat = "apple,t6030-display-subsystem",
    .marker = "apple,t6030-handoff",
    .optin = "aurora,t6030-dcp",
    .always = true,
    .ext = true,
    /* Only read when no build matches: dart-dcp is still locked on every boot, as before. */
    .uuid = DCP6_UUID,
    .fws = dcp_fws_t6030,
    .nfws = ARRAY_SIZE(dcp_fws_t6030),
    .coproc = 0x28ec00000UL,
    .dart_dcp = 0x28d30c000UL,
    .dart_disp = 0x28d304000UL,
    .vm_base = DCP6_DART_VM_BASE,
    .vm_size = DCP6_DART_VM_SIZE,
    .pmgr_disp_cpu = 0x350710000UL,
    .nubs = dcp6_nubs_t6030,
    .nnubs = ARRAY_SIZE(dcp6_nubs_t6030),
};

/*
 * T8122 (M3 MacBook Air J613/J615, 14" M3 MacBook Pro J504, any T8122 board). No board list: a
 * board is admitted by its ADT, which must name the DCP image this profile was checked against
 * (the per-OS pinned uuid below; the J504's names DCP8_UUID on 14.x, as the Airs' do). Addresses,
 * segments, DART windows and the display power state come from the ADT. pmgr_disp_cpu is
 * ps_disp_cpu of the open T8122 PMGR device tree (pmgr 0x2d0700000, state 0x10000); it is only
 * compared with the ADT's, for the device tree. The generalised handoff publishes when armed and
 * every check passes; otherwise it publishes nothing and the Mac keeps the framebuffer.
 */

/*
 * T8122 (M3 MacBook Air J613/J615) DCP images by OS. The 14.7 native image stays pinned; 27.2
 * generalises J613/J615 off the 25G83-only special profile below and onto this profile with
 * the 27.2 image UUID. The exact-UUID and segment validation are kept for both builds.
 */
static const struct dcp_fw dcp_fws_t8122[] = {
    {.os_fw = V14_7, .os_fw_name = "14.7", .uuid = DCP8_UUID},
    {.os_fw = V27_2, .os_fw_name = "27.2", .uuid = "93FA4B31-BB97-3B2A-8673-49EA489EE9C1"},
};

static const struct dcp_soc dcp_soc_t8122 = {
    .name = "T8122",
    .chip = T8122,
    .compat = "apple,t8122",
    .boards_desc = "T8122",
    .dcp_compat = "apple,t8122-dcp",
    .disp_compat = "apple,t8122-display-subsystem",
    .marker = "apple,t8122-handoff",
    .optin = "aurora,t8122-dcp",
    /*
     * On a J613 the dcp __OS_LOG buffer was seen inside the RAM handed to Linux on every boot
     * checked, and armed J613 boots have shown the reservation. Reserve it on every T8122 boot,
     * as on T6030: it only keeps the running DCP's buffer away from Linux.
     */
    .oslog_always = true,
    .describe = true,
    .adt_psreg = true,
    /* Only read when no build matches (the dry-run/lock decision), as before the build rows. */
    .uuid = DCP8_UUID,
    .fws = dcp_fws_t8122,
    .nfws = ARRAY_SIZE(dcp_fws_t8122),
    .pmgr_disp_cpu = 0x2d0710000UL,
};

/* Both Air models use the exact 25G83 DCP profile; J615 also requires its opt-in. */
static const char *const dcp_boards_j613[] = {"apple,j613", "apple,j615", NULL};

static const struct dcp_soc dcp_soc_j613_25g83 = {
    .name = "J613-25G83",
    .chip = T8122,
    .compat = "apple,t8122",
    .boards = dcp_boards_j613,
    .boards_desc = "J613/J615",
    .dcp_compat = "apple,t8122-dcp",
    .disp_compat = "apple,t8122-display-subsystem",
    .marker = "apple,j613-25g83-mapping-handoff",
    .optin = "aurora,t8122-dcp",
    .oslog_always = true,
    .describe = true,
    .adt_psreg = true,
    .fw25 = true,
    .uuid = "C042E95C-B9D8-3F0E-94B3-582A08AA6FDD",
    .os_fw = V26_6_2,
    .os_fw_name = "26.6.2",
    .pmgr_disp_cpu = 0x2d0710000UL,
};

/* Explicit kernel profile; neither system firmware nor a topology test selects it. */
static bool dcp25_selected(void *dt)
{
    int node = fdt_path_offset(dt, "dcp"), len;
    const fdt32_t *profile =
        node < 0 ? NULL : fdt_getprop(dt, node, "apple,j613-25g83-profile", &len);
    return profile && len == 4 && fdt32_ld(profile) == 1;
}

/*
 * T6031 (M3 Max: J514C, J516C; no board list, the ADT admits a board). The display block is
 * T6030's moved to 0x3_8400_0000: dcp, dart-dcp and dart-disp0 are checked against these addresses,
 * both DARTs' DVA window against T6030's. pmgr_disp_cpu is ps_disp_cpu of t6031-pmgr.dtsi; the
 * display power state itself is read from the PMGR devices /arm-io/dcp's ADT clock-gates name.
 * Segments come from the ADT, as on T8122.
 */
/*
 * T6031 (M3 Max J514C/J516C) DCP images by OS. The 14.7 arm keeps the long-standing unpinned
 * behaviour (any_uuid: the running ADT image is published); 27.2 (T603x high-core) pins the
 * exact 27.2 image UUID, the same exact-UUID whitelist the other refmac SoCs use.
 */
static const struct dcp_fw dcp_fws_t6031[] = {
    {.os_fw = V14_7, .os_fw_name = "14.7", .any_uuid = true},
    {.os_fw = V27_2, .os_fw_name = "27.2", .uuid = "0C885956-0484-36CA-97D6-0255FA2D4F9E"},
};

static const struct dcp_soc dcp_soc_t6031 = {
    .name = "T6031",
    .chip = T6031,
    .compat = "apple,t6031",
    .boards_desc = "T6031",
    .dcp_compat = "apple,t6031-dcp",
    .disp_compat = "apple,t6031-display-subsystem",
    .marker = "apple,t6031-handoff",
    .optin = "aurora,t6031-dcp",
    .oslog_always = true,
    .adt_psreg = true,
    .chip_gate = true,
    .any_uuid = true,
    .log_streams = true,
    .fws = dcp_fws_t6031,
    .nfws = ARRAY_SIZE(dcp_fws_t6031),
    .coproc = 0x386c00000UL,
    .dart_dcp = 0x38530c000UL,
    .dart_disp = 0x385304000UL,
    .vm_base = DCP6_DART_VM_BASE,
    .vm_size = DCP6_DART_VM_SIZE,
    .pmgr_disp_cpu = 0x2922802a0UL,
};

/*
 * T6034 (M3 Max with the 30-core GPU: J514M, J516M; every T6034 board, one T6034 namespace). The
 * display block is T6031's, but nothing here is fixed: dcp, dart-dcp and dart-disp0 are taken
 * from the ADT, both DARTs' DVA windows from their ADT vm-base/vm-size, the segments from the
 * iop-dcp-nub and the display power state from /arm-io/dcp's clock-gates. A board is admitted by
 * its ADT's DCP image: on 14.7 it must be the image measured on a J514M (F493F03E-..., the J516C
 * image). 27.2 has its own profile, dcp_soc_t6034_27. An image no row names gets a dry run that
 * leaves dart-dcp unlocked (the lock stays until reset, and a kernel that refuses the image could
 * not undo it). Armed by chosen.aurora,t6034-dcp=1
 * (dt_set_m3_defaults() sets it unless a config line set it); marker apple,t6034-handoff, and
 * the kernel device tree must use apple,t6034-dcp and apple,t6034-display-subsystem.
 */
static const struct dcp_fw dcp_fws_t6034[] = {
    {.os_fw = V14_7, .os_fw_name = "14.7", .uuid = "F493F03E-CC40-3D89-9A08-5F259BA2B246"},
};

static const struct dcp_soc dcp_soc_t6034 = {
    .name = "T6034",
    .chip = T6034,
    .compat = "apple,t6034",
    .boards_desc = "T6034",
    .dcp_compat = "apple,t6034-dcp",
    .disp_compat = "apple,t6034-display-subsystem",
    .marker = "apple,t6034-handoff",
    .optin = "aurora,t6034-dcp",
    .oslog_always = true,
    .adt_psreg = true,
    .chip_gate = true,
    .log_streams = true,
    .fws = dcp_fws_t6034,
    .nfws = ARRAY_SIZE(dcp_fws_t6034),
    .ext = true, /* dcpext0/1, opt-in by aurora,t6034-dcpext / -dispext */
};

/*
 * T6034 on 27.2 (26B123). Its image is the T6031's: the 26B123 build manifest gives J514M and
 * J516M the same t603xdcp file, digest for digest, as J514C and J516C, and the device trees in
 * that build describe dcp, dart-dcp, disp0 and dart-disp0 with the same bytes. So the kernel
 * drives it as it drives a T6031's: the T6034 device trees describe the block with the T6031
 * nodes, and the marker is the T6031's. Addresses still come from the ADT, as above. The switch
 * stays aurora,t6034-dcp. No external displays.
 */
static const struct dcp_fw dcp_fws_t6034_27[] = {
    {.os_fw = V27_2, .os_fw_name = "27.2", .uuid = "0C885956-0484-36CA-97D6-0255FA2D4F9E"},
};

static const struct dcp_soc dcp_soc_t6034_27 = {
    .name = "T6034",
    .chip = T6034,
    .compat = "apple,t6034",
    .boards_desc = "T6034",
    .dcp_compat = "apple,t6031-dcp",
    .disp_compat = "apple,t6031-display-subsystem",
    .marker = "apple,t6031-handoff",
    .optin = "aurora,t6034-dcp",
    .oslog_always = true,
    .adt_psreg = true,
    .chip_gate = true,
    .log_streams = true,
    .fws = dcp_fws_t6034_27,
    .nfws = ARRAY_SIZE(dcp_fws_t6034_27),
};

/*
 * The T6041 display block's DCP firmware rows, shared by the M4 Pro (T6040) and the M4 Max
 * (T6041): both chips load the same DCP image for an OS release (26.6.2: 6CC9349E on the J616s and
 * the J616C). Keyed by OS firmware: 26.6.2 leaves UUID selection to the kernel board record, while
 * 27.2 (26B123) and 27.2.1 (26B131) pin the DCP image on dcp and dcpext and publish
 * /arm-io/disp0's firmware clocks on dcp. Display nodes stay disabled.
 */
static const struct dcp_fw dcp_fws_t6041_block[] = {
    {.os_fw = V26_6_2, .os_fw_name = "26.6.2", .any_uuid = true},
    {.os_fw = V27_2,
     .os_fw_name = "27.2",
     .uuid = "964EDE5B-8F78-38C2-A727-519CC9F0AF27",
     .disp0_clocks = true},
#ifdef ESP_STAGE2
    {.os_fw = V27_2,
     .os_fw_name = "27.2",
     .uuid = "71F140DC-F18D-31B3-9772-537A5CC8400D",
     .disp0_clocks = true},
#endif /* ESP_STAGE2 */
};

/*
 * T6041 display block of the M4 Pro (T6040: J614s, J616s, J773s). The DCP maps through dart-dcp
 * SID 23 and the display and its piodma through dart-disp0 SIDs 0 and 16, of 32 streams each (ADT
 * sid, sid-count, l2-tt-N). The addresses are this ADT's, after the arm-io ranges; segments and
 * the display power state come from the ADT. It runs the block's firmware rows,
 * dcp_fws_t6041_block (26.6.2 unpinned, 27.2 pinned). No opt-in and no board list: nothing happens
 * unless the ADT (dcp6_adt_describes()) and the device tree (dcp6_dt_describes()) describe this
 * display block, and the display nodes stay disabled.
 */
static const struct dcp_soc dcp_soc_t6041 = {
    .name = "T6041",
    .chip = T6040,
    .compat = "apple,t6040",
    .boards_desc = "T6040",
    .dcp_compat = "apple,t6041-dcp",
    .disp_compat = "apple,display-subsystem",
    .marker = "apple,t6041-handoff",
    .adt_psreg = true,
    .chip_gate = true,
    .log_streams = true,
    .sids = true,
    .sid_dcp = 23,
    .sid_disp = 0,
    .sid_piodma = 16,
    .streams = 32,
    .fws = dcp_fws_t6041_block,
    .nfws = ARRAY_SIZE(dcp_fws_t6041_block),
    .coproc = 0x402e00000UL,
    .dart_dcp = 0x402340000UL,
    .dart_disp = 0x402300000UL,
    .vm_base = DCP6_DART_VM_BASE,
    .vm_size = DCP6_DART_VM_SIZE,
};

/*
 * The same T6041 display block on the M4 Max itself (T6041: J616C, J614C, J575C; no board list).
 * Their ADTs have the J616s's addresses and streams: dcp at 0x402e00000 through dart-dcp SID 23,
 * disp0 and its piodma through dart-disp0 SIDs 0 and 16, of 32 streams each; the iop-dcp-nub
 * segments come from the ADT as on the J616s. It runs the block's firmware rows,
 * dcp_fws_t6041_block.
 */
static const struct dcp_soc dcp_soc_t6041_max = {
    .name = "T6041",
    .chip = T6041,
    .compat = "apple,t6041",
    .boards_desc = "T6041",
    .dcp_compat = "apple,t6041-dcp",
    .disp_compat = "apple,display-subsystem",
    .marker = "apple,t6041-handoff",
    .adt_psreg = true,
    .chip_gate = true,
    .log_streams = true,
    .sids = true,
    .sid_dcp = 23,
    .sid_disp = 0,
    .sid_piodma = 16,
    .streams = 32,
    .fws = dcp_fws_t6041_block,
    .nfws = ARRAY_SIZE(dcp_fws_t6041_block),
    .coproc = 0x402e00000UL,
    .dart_dcp = 0x402340000UL,
    .dart_disp = 0x402300000UL,
    .vm_base = DCP6_DART_VM_BASE,
    .vm_size = DCP6_DART_VM_SIZE,
};

/*
 * T6050 (M5 Pro/Max). Every display coprocessor iBoot leaves running writes an __OS_LOG buffer in
 * RAM handed to the OS, so those are reserved on every boot. The internal display handoff is
 * t6050_handoff().
 */
static const struct dcp_soc dcp_soc_t6050 = {
    .name = "T6050",
    .chip = T6050,
    .compat = "apple,t6050",
    .dcp_compat = "apple,t6050-dcp",
    .disp_compat = "apple,display-subsystem",
    .os_fw = V27_0,
    .os_fw_name = "27.0",
    .t6050 = true,
};

static const struct dcp_soc *const dcp_socs[] = {&dcp_soc_t6030, &dcp_soc_t8122, &dcp_soc_t6031,
                                                 &dcp_soc_t6034, &dcp_soc_t6041, &dcp_soc_t6041_max,
                                                 &dcp_soc_t6050};

struct dcp6_seg {
    u64 phys;
    u64 size; /* rounded up to 16K */
    u64 remap;
    u32 flags;
};

struct dcp6_run {
    u64 dva; /* 36-bit DART address */
    u64 phys;
    u64 size;
    int seg;
};

struct dcp6_sid {
    const char *what;
    int sid;
    bool ok;
    int nruns;
    struct dcp6_run runs[DCP6_MAX_RUNS];
    u32 fb_pages; /* no panel: display pages in iBoot's dummy framebuffer, not handed over */
};

enum { VM_DCP, VM_DISP }; /* dart-dcp, dart-disp0 */

/* A display pipe's firmware clocks: its ADT clock-ids and their /arm-io clock-frequencies */
struct dcp6_clocks {
    u32 n, id[DCP6_CLOCKS_MAX], hz[DCP6_CLOCKS_MAX];
};

/* Per-kboot state, used by the armed part. Reset on every call. */
static struct {
    const struct dcp_soc *soc;
    const struct dcp_fw *fw; /* matched OS firmware row, or NULL */
    struct dcp_fw fw_single;
    struct dcp6_clocks clk;          /* /arm-io/disp0's, for dcp */
    u64 coproc, dart_dcp, dart_disp; /* as checked against the ADT */
    u64 vm_base[2], vm_size[2];      /* DVA windows of dart-dcp and dart-disp0 */
    bool vm_ok;
    int nnubs;
    const char *nubs[DCP6_NUBS_MAX];
    int nsegs, seg_text, seg_oslog, seg_vram; /* seg_vram -1: no panel, no framebuffer segment */
    bool no_panel;       /* headless T6041 sleep host: internal DCP runs with no panel */
    u64 vram, vram_size; /* ADT /vram, iBoot's boot framebuffer */
    struct dcp6_seg_def derived[DCP6_SEGS_MAX];
    char derived_names[DCP6_SEGS_MAX][2][DCP6_DEF_LEN]; /* heap segments' names */
    bool mmio_ok;     /* display domain on and the register reads below did not fault */
    bool dcp_running; /* ASC CPU_CONTROL RUN */
    bool dcp_locked;  /* dart-dcp PROTECT_TTBR_TCR set (by iBoot or by us) */
    bool lock_due;    /* not always: dart-dcp is to be locked once the handoff's checks pass */
    bool disp_locked; /* dart-disp0 PROTECT_TTBR_TCR set */
    bool segs_ok;     /* iop-dcp-nub segments parsed and checked */
    struct dcp6_seg segs[DCP6_SEGS_MAX];
    struct dcp6_sid sid[3]; /* dcp SID 5, display SID 0, piodma SID 4 */
    char uuid[40];          /* the DCP image the handoff publishes, once checked */
} dcp6;

static bool t6041_dcpext_only(void);
static const struct dcp_fw *t6041_ext_select_fw(const struct dcp_soc *soc, u32 cur);

static const struct dcp_fw *dcp6_match_fw(const struct dcp_soc *soc, u32 cur, const char *uuid,
                                          u32 len)
{
    if (!uuid)
        return NULL;
    for (int i = 0; i < soc->nfws; i++) {
        const struct dcp_fw *fw = &soc->fws[i];
        if (fw->os_fw == V_UNKNOWN || fw->os_fw != cur || !fw->uuid)
            continue;
        if (len == strlen(fw->uuid) + 1 && !memcmp(uuid, fw->uuid, len))
            return fw;
    }
    return NULL;
}

static const struct dcp_fw *dcp6_select_fw(const struct dcp_soc *soc)
{
    u32 cur = firmware_os_components();
    if (cur == V_UNKNOWN)
        return NULL;
    if (soc->fws) {
        const struct dcp_fw *fallback = NULL;
        for (int i = 0; i < soc->nfws; i++) {
            if (soc->fws[i].os_fw != V_UNKNOWN && soc->fws[i].os_fw == cur) {
                fallback = &soc->fws[i];
                break;
            }
        }
        int nub = adt_path_offset(adt, DCP6_NUB);
        if (nub >= 0) {
            u32 len = 0;
            const char *uuid = adt_getprop(adt, nub, "uuid", &len);
            const struct dcp_fw *fw = dcp6_match_fw(soc, cur, uuid, len);
            return fw ? fw : fallback;
        }
        if (t6041_dcpext_only()) {
            const struct dcp_fw *fw = t6041_ext_select_fw(soc, cur);
            return fw ? fw : fallback;
        }
        return fallback;
    }
    if (soc->os_fw == V_UNKNOWN || soc->os_fw != cur)
        return NULL;
    dcp6.fw_single = (struct dcp_fw){
        .os_fw = soc->os_fw,
        .os_fw_name = soc->os_fw_name,
        .uuid = soc->uuid,
        .any_uuid = soc->any_uuid,
    };
    return &dcp6.fw_single;
}

/* ---- small helpers ---- */

static int dcp6_sid_dcp(void)
{
    return dcp6.soc->sids ? dcp6.soc->sid_dcp : DCP6_SID_DCP;
}

static int dcp6_sid_disp(void)
{
    return dcp6.soc->sids ? dcp6.soc->sid_disp : DCP6_SID_DISP;
}

static int dcp6_sid_piodma(void)
{
    return dcp6.soc->sids ? dcp6.soc->sid_piodma : DCP6_SID_PIODMA;
}

static int dcp6_streams(void)
{
    return dcp6.soc->sids ? dcp6.soc->streams : DART_T8110_STREAMS;
}

static bool dcp6_overlaps(u64 a, u64 a_size, u64 b, u64 b_size)
{
    if (!a_size || !b_size)
        return false;
    u64 a_last = (a_size - 1) > (~0ULL - a) ? ~0ULL : a + (a_size - 1);
    u64 b_last = (b_size - 1) > (~0ULL - b) ? ~0ULL : b + (b_size - 1);

    return a <= b_last && b <= a_last;
}

/* The boot framebuffer's size; 0 when it is empty or does not fit in 64 bits */
static u64 dcp6_fb_size(void)
{
    u64 size;
    return __builtin_mul_overflow(cur_boot_args.video.stride, cur_boot_args.video.height, &size)
               ? 0
               : size;
}

static int dcp6_adt_u32(int node, const char *name, u32 *val)
{
    u32 len = 0;
    const void *p = adt_getprop(adt, node, name, &len);
    if (!p || len != sizeof(*val))
        return -1;
    memcpy(val, p, sizeof(*val));
    return 0;
}

/*
 * Panel user-accessible SDR maximum in nits (16.16 fixed point in ADT /backlight-override or
 * /backlight), or 0 when absent or out of range (1..10000). When /backlight-override carries the
 * property, its value decides so an invalid override does not fall back to /backlight.
 */
static u32 dcp6_adt_max_nits(void)
{
    static const char *const paths[] = {"/backlight-override", "/backlight"};

    for (size_t i = 0; i < ARRAY_SIZE(paths); i++) {
        int bl = adt_path_offset(adt, paths[i]);
        if (bl < 0 || !adt_getprop(adt, bl, "user-accessible-max-nits", NULL))
            continue;
        u32 val;
        if (dcp6_adt_u32(bl, "user-accessible-max-nits", &val))
            return 0;
        u32 nits = val >> 16;
        return nits && nits <= 10000 ? nits : 0;
    }
    return 0;
}

static int dcp6_adt_u64(int node, const char *name, u64 *val)
{
    u32 len = 0;
    const void *p = adt_getprop(adt, node, name, &len);
    if (!p || len != sizeof(*val))
        return -1;
    memcpy(val, p, sizeof(*val));
    return 0;
}

static int dcp6_adt_u64_pair(int node, const char *name, u64 *a, u64 *b)
{
    u64 v[2];
    u32 len = 0;
    const void *p = adt_getprop(adt, node, name, &len);
    if (!p || len != sizeof(v))
        return -1;
    memcpy(v, p, sizeof(v));
    *a = v[0];
    *b = v[1];
    return 0;
}

/* reg[idx] of an ADT node, with the /arm-io ranges applied */
static int dcp6_adt_reg(const char *path, int idx, u64 *addr)
{
    int adt_path[8];
    int node = adt_path_offset_trace(adt, path, adt_path);
    if (node < 0)
        return -1;
    return adt_get_reg(adt, adt_path, "reg", idx, addr, NULL);
}

/* An ADT address against the SoC's: equal to it, or, with none given, a 16K-aligned address */
static bool dcp6_addr_is(u64 adt_addr, u64 want)
{
    if (want)
        return adt_addr == want;
    return adt_addr && !(adt_addr & (SZ_16K - 1));
}

static int dcp6_dram(u64 *base, u64 *size)
{
    int chosen = adt_path_offset(adt, "/chosen");
    if (chosen < 0 || dcp6_adt_u64(chosen, "dram-base", base) ||
        dcp6_adt_u64(chosen, "dram-size", size) || !*size || *base + *size <= *base)
        bail("no usable /chosen dram-base/dram-size\n");
    return 0;
}

/* Name number idx in a ';'-separated ADT segment-names list */
static bool dcp6_seg_name_is(const char *names, u32 len, int idx, const char *want)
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
           (i + n == len || names[i + n] == ';' || names[i + n] == 0);
}

/* An ADT uuid string: 8-4-4-4-12 hexadecimal digits and its NUL, exactly */
static bool dcp6_is_uuid(const char *s, u32 len)
{
    if (!s || len != 37 || s[36])
        return false;
    for (int i = 0; i < 36; i++) {
        char c = s[i];
        bool hex = (c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') || (c >= 'a' && c <= 'f');
        if ((i == 8 || i == 13 || i == 18 || i == 23) ? c != '-' : !hex)
            return false;
    }
    return true;
}

/* DART address of a segment's remap: the 36-bit DVA */
static u64 dcp6_dva(u64 remap)
{
    return remap & DART_DVA_MASK;
}

/* A 36-bit DVA in the form a DART's apple,dma-range and iommu-addresses use */
static u64 dcp6_alias(int vm, u64 dva)
{
    return (dcp6.vm_base[vm] & ~DART_DVA_MASK) | dva;
}

static int dcp6_guard_begin(void)
{
    int before = exc_count;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    return before;
}

/* Returns -1 if a synchronous abort or an SError was taken since dcp6_guard_begin() */
static int dcp6_guard_end(int before)
{
    sysop("dsb sy");
    sysop("isb");
    exc_guard = GUARD_OFF;
    return exc_count == before ? 0 : -1;
}

static int dcp6_resv_node_conflict(void *dt, u64 base, u64 size, const char *what)
{
    int resv = fdt_path_offset(dt, "/reserved-memory");
    if (resv < 0)
        return 0;
    int node;
    fdt_for_each_subnode(node, dt, resv)
    {
        const char *status = fdt_getprop(dt, node, "status", NULL);
        if (status && !strcmp(status, "disabled"))
            continue;
        int len;
        const fdt64_t *reg = fdt_getprop(dt, node, "reg", &len);
        if (!reg || len <= 0)
            continue;
        for (int k = 0; (k + 2) * (int)sizeof(fdt64_t) <= len; k += 2) {
            u64 a = fdt64_ld(&reg[k]), s = fdt64_ld(&reg[k + 1]);
            if (dcp6_overlaps(base, size, a, s)) {
                const char *name = fdt_get_name(dt, node, NULL);
                bail("%s 0x%lx+0x%lx overlaps /reserved-memory/%s\n", what, base, size,
                     name ? name : "?");
            }
        }
    }
    return 0;
}

/* Whether [base, base+size) overlaps an enabled /reserved-memory node or a /memreserve/ entry */
static int dcp6_resv_conflict(void *dt, u64 base, u64 size, const char *what)
{
    int n = fdt_num_mem_rsv(dt);
    for (int i = 0; i < n; i++) {
        u64 a, s;
        if (!fdt_get_mem_rsv(dt, i, &a, &s) && dcp6_overlaps(base, size, a, s))
            bail("%s 0x%lx+0x%lx overlaps /memreserve/ 0x%lx+0x%lx\n", what, base, size, a, s);
    }

    return dcp6_resv_node_conflict(dt, base, size, what);
}

/*
 * A /memreserve/ entry that wholly contains __OS_LOG already keeps it from the OS.
 * Reject partial overlaps and conflicts with enabled /reserved-memory nodes.
 */
static int dcp6_oslog_conflict(void *dt, u64 base, u64 size)
{
    if (!size || base + size < base)
        bail("__OS_LOG 0x%lx+0x%lx has an invalid extent\n", base, size);

    int n = fdt_num_mem_rsv(dt);
    for (int i = 0; i < n; i++) {
        u64 a, s;
        if (fdt_get_mem_rsv(dt, i, &a, &s) || !dcp6_overlaps(base, size, a, s))
            continue;
        if (a + s < a || base < a || base + size > a + s)
            bail("__OS_LOG 0x%lx+0x%lx straddles /memreserve/ 0x%lx+0x%lx\n", base, size, a, s);
        dlog_debug("__OS_LOG 0x%lx+0x%lx lies inside /memreserve/ 0x%lx+0x%lx\n", base, size, a, s);
    }

    return dcp6_resv_node_conflict(dt, base, size, "__OS_LOG");
}

static int dcp6_carveout_conflict(u64 base, u64 size, const char *what)
{
    for (size_t j = 0; j < mcc_carveout_count; j++)
        if (dcp6_overlaps(base, size, mcc_carveouts[j].base, mcc_carveouts[j].size))
            bail("%s 0x%lx+0x%lx overlaps memory carveout 0x%lx+0x%lx\n", what, base, size,
                 mcc_carveouts[j].base, mcc_carveouts[j].size);
    return 0;
}

/*
 * Existing /reserved-memory/<name> with exactly this no-map reg: returns its offset (the
 * reservation is already there), -FDT_ERR_NOTFOUND if there is no such node, or -FDT_ERR_EXISTS
 * if a node of that name exists with other contents (or the lookup failed).
 */
static int dcp6_find_resv(void *dt, const char *name, u64 base, u64 size)
{
    int resv = fdt_path_offset(dt, "/reserved-memory");
    if (resv < 0)
        return -FDT_ERR_EXISTS;
    int node = fdt_subnode_offset(dt, resv, name);
    if (node == -FDT_ERR_NOTFOUND)
        return node;
    if (node < 0)
        return -FDT_ERR_EXISTS;
    int len;
    const fdt64_t *reg = fdt_getprop(dt, node, "reg", &len);
    if (!reg || len != 2 * sizeof(fdt64_t) || fdt64_ld(&reg[0]) != base ||
        fdt64_ld(&reg[1]) != size || !fdt_getprop(dt, node, "no-map", NULL))
        return -FDT_ERR_EXISTS;
    return node;
}

/* Add /reserved-memory/<name> (reg, no-map, phandle). Returns its phandle, 0 on failure. */
static u32 dcp6_add_resv(void *dt, const char *name, u64 base, u64 size, const char *compat)
{
    fdt64_t reg[2];
    u32 phandle;

    int resv = fdt_path_offset(dt, "/reserved-memory");
    if (resv < 0)
        return 0;
    int node = fdt_add_subnode(dt, resv, name);
    if (node < 0)
        return 0;
    fdt64_st(&reg[0], base);
    fdt64_st(&reg[1], size);
    int err = fdt_generate_phandle(dt, &phandle);
    if (!err)
        err = fdt_setprop_u32(dt, node, "phandle", phandle);
    if (!err)
        err = fdt_setprop(dt, node, "reg", reg, sizeof(reg));
    if (!err && compat)
        err = fdt_setprop_string(dt, node, "compatible", compat);
    if (!err)
        err = fdt_setprop_empty(dt, node, "no-map");
    return err ? 0 : phandle;
}

/* A scratch copy of the DT, for an all-or-nothing edit */
static void *dcp6_scratch(void *dt)
{
    int size = fdt_totalsize(dt);
    void *scratch = malloc(size);
    if (!scratch) {
        dlog("no memory for a DT copy (%d bytes)\n", size);
        return NULL;
    }
    memcpy(scratch, dt, size);
    return scratch;
}

/* Replace dt by scratch (same buffer size) if it is a valid DT; frees scratch either way */
static int dcp6_commit(void *dt, void *scratch)
{
    int ret = -1;
    if (fdt_check_header(scratch) == 0 && fdt_totalsize(scratch) == fdt_totalsize(dt)) {
        memcpy(dt, scratch, fdt_totalsize(scratch));
        ret = 0;
    } else {
        dlog("DT copy is not valid, nothing changed\n");
    }
    free(scratch);
    return ret;
}

/* ---- the SoC's nubs ---- */

/* The iop nub path of an owner such as dcp or dcpext0 */
static void dcp6_nub_path(char *path, size_t len, const char *owner)
{
    snprintf(path, len, "/arm-io/%s/iop-%s-nub", owner, owner);
}

/*
 * The nubs whose __OS_LOG is reserved: the SoC's list, or every iop nub of dcp, dcpext and
 * dcpext0..7 that the ADT has.
 */
static void dcp6_find_nubs(void)
{
    static const char *const owners[] = {
        "dcp",     "dcpext",  "dcpext0", "dcpext1", "dcpext2",
        "dcpext3", "dcpext4", "dcpext5", "dcpext6", "dcpext7",
    };
    const struct dcp_soc *soc = dcp6.soc;

    dcp6.nnubs = 0;
    if (soc->nubs) {
        for (int i = 0; i < soc->nnubs && i < DCP6_NUBS_MAX; i++)
            dcp6.nubs[dcp6.nnubs++] = soc->nubs[i];
        return;
    }
    for (size_t i = 0; i < ARRAY_SIZE(owners) && dcp6.nnubs < DCP6_NUBS_MAX; i++) {
        char path[DCP6_NAME_LEN];
        dcp6_nub_path(path, sizeof(path), owners[i]);
        if (adt_path_offset(adt, path) >= 0)
            dcp6.nubs[dcp6.nnubs++] = owners[i];
    }
}

/* ---- the reserved __OS_LOG buffers ---- */

/*
 * The __OS_LOG segment of one nub: flags 0xa, named __OS_LOG, remap == phys (a physical buffer),
 * 16K aligned, inside DRAM. Returns 0 and the reservation (size rounded up to 16K).
 */
static int dcp6_get_oslog(const char *owner, const char *nub_path, u64 *phys, u64 *size)
{
    int nub = adt_path_offset(adt, nub_path);
    if (nub < 0)
        bail("%s: no %s\n", owner, nub_path);

    u32 len = 0, names_len = 0;
    const struct adt_segment_ranges *seg = adt_getprop(adt, nub, "segment-ranges", &len);
    const char *names = adt_getprop(adt, nub, "segment-names", &names_len);
    if (!seg || !len || len % sizeof(*seg) || len > 16 * sizeof(*seg) || !names)
        bail("%s: missing or bad segment-ranges/-names (len %u)\n", owner, len);

    int found = -1;
    for (u32 i = 0; i < len / sizeof(*seg); i++) {
        struct adt_segment_ranges r;
        memcpy(&r, &seg[i], sizeof(r));
        if (r.unk != SEG_FLAGS_OSLOG)
            continue;
        if (found >= 0)
            bail("%s: more than one __OS_LOG segment\n", owner);
        found = i;
        if (!dcp6_seg_name_is(names, names_len, i, "__OS_LOG"))
            bail("%s: segment %u has __OS_LOG flags but another name\n", owner, i);
        if (r.remap != r.phys)
            bail("%s: __OS_LOG remap 0x%lx is not its physical address 0x%lx\n", owner, r.remap,
                 r.phys);
        *phys = r.phys;
        *size = ALIGN_UP((u64)r.size, SZ_16K);
    }
    if (found < 0)
        bail("%s: no __OS_LOG segment\n", owner);

    u64 dram_base, dram_size;
    if (dcp6_dram(&dram_base, &dram_size))
        return -1;
    if (!*phys || !*size || *size > DCP6_OSLOG_MAX || (*phys & (SZ_16K - 1)) || *phys < dram_base ||
        *phys + *size > dram_base + dram_size)
        bail("%s: bad __OS_LOG 0x%lx+0x%lx\n", owner, *phys, *size);
    return 0;
}

/*
 * The running coprocessors write their __OS_LOG buffers from before aura starts. Stage 1 loads
 * this image at its own base and start.S then copies the file part of it away (aura-raw.ld keeps
 * that part below 0x120000, where the panel DCP's buffer was seen with the stage 1 these builds
 * were checked with). If a buffer lies on the loaded file part, the coprocessor may have written
 * over aura's code or data before the copy: say so loudly, and mark it in /chosen for the OS
 * side. The buffer is still reserved, because the coprocessor keeps writing it; nothing else can
 * be undone at this point.
 */
static bool dcp6_oslog_on_file_part(const char *owner, u64 phys, u64 size, fdt64_t *marker)
{
    u64 base, len;

    kboot_loaded_file_part(&base, &len);
    if (!dcp6_overlaps(phys, size, base, len))
        return false;
    dlog("WARNING: %s __OS_LOG 0x%lx+0x%lx overlaps aura where stage 1 loaded it (0x%lx+0x%lx)\n",
         owner, phys, size, base, len);
    dlog("WARNING: its coprocessor may have changed aura there; aura was only checked with a "
         "stage 1 that leaves the first 0x120000 bytes clear\n");
    marker[0] = cpu_to_fdt64(phys);
    marker[1] = cpu_to_fdt64(size);
    return true;
}

static __attribute__((noinline)) void dcp6_reserve_oslogs(void *dt)
{
    struct {
        u64 phys, size;
        bool add;
        char name[DCP6_NAME_LEN];
    } logs[DCP6_NUBS_MAX];
    int nadd = 0, have = 0, nover = 0;
    fdt64_t over[DCP6_NUBS_MAX][2];

    for (int i = 0; i < dcp6.nnubs; i++) {
        char nub[DCP6_NAME_LEN];
        logs[i].add = false;
        dcp6_nub_path(nub, sizeof(nub), dcp6.nubs[i]);
        if (dcp6_get_oslog(dcp6.nubs[i], nub, &logs[i].phys, &logs[i].size))
            continue;
        if (dcp6_oslog_on_file_part(dcp6.nubs[i], logs[i].phys, logs[i].size, over[nover]))
            nover++;
        snprintf(logs[i].name, sizeof(logs[i].name), DCP6_OSLOG_NODE "@%lx", logs[i].phys);

        int existing = dcp6_find_resv(dt, logs[i].name, logs[i].phys, logs[i].size);
        if (existing >= 0) {
            have++;
            continue;
        }
        if (existing != -FDT_ERR_NOTFOUND) {
            dlog("%s: /reserved-memory/%s exists with other contents\n", dcp6.nubs[i],
                 logs[i].name);
            continue;
        }

        bool bad = false;
        for (int j = 0; j < i; j++)
            if (logs[j].add &&
                dcp6_overlaps(logs[i].phys, logs[i].size, logs[j].phys, logs[j].size)) {
                dlog("%s: __OS_LOG overlaps %s's\n", dcp6.nubs[i], dcp6.nubs[j]);
                bad = true;
            }
        if (bad || dcp6_oslog_conflict(dt, logs[i].phys, logs[i].size) ||
            dcp6_carveout_conflict(logs[i].phys, logs[i].size, "__OS_LOG"))
            continue;
        logs[i].add = true;
        nadd++;
    }

    if (nover) {
        int chosen = fdt_path_offset(dt, "/chosen");
        if (chosen < 0 || fdt_setprop(dt, chosen, DCP6_OVERLAP_PROP, over, nover * sizeof(over[0])))
            dlog("could not set /chosen/" DCP6_OVERLAP_PROP "\n");
    }

    if (!nadd) {
        if (have)
            dlog("%d __OS_LOG reservation(s) already present\n", have);
        return;
    }

    void *scratch = dcp6_scratch(dt);
    if (!scratch)
        return;
    for (int i = 0; i < dcp6.nnubs; i++) {
        if (!logs[i].add)
            continue;
        u32 ph = dcp6_add_resv(scratch, logs[i].name, logs[i].phys, logs[i].size, NULL);
        int resv = fdt_path_offset(scratch, "/reserved-memory");
        int node = resv < 0 ? resv : fdt_subnode_offset(scratch, resv, logs[i].name);
        if (!ph || node < 0 || fdt_setprop_empty(scratch, node, DCP6_OSLOG_PROP)) {
            dlog("could not add the __OS_LOG reservations (DT full?), none added\n");
            free(scratch);
            return;
        }
    }
    if (dcp6_commit(dt, scratch))
        return;

    dlog("%d __OS_LOG buffer(s) reserved, %d already present\n", nadd, have);
    for (int i = 0; i < dcp6.nnubs; i++)
        if (logs[i].add)
            dlog_debug("%s __OS_LOG reserved: /reserved-memory/%s (0x%lx+0x%lx, no-map)\n",
                       dcp6.nubs[i], logs[i].name, logs[i].phys, logs[i].size);
}

/* ---- ADT description (dry run) ---- */

static void dcp6_describe_u32s(int node, const char *path, const char *prop)
{
    u32 len = 0;
    const u32 *v = adt_getprop(adt, node, prop, &len);
    if (!v || !len || len % 4) {
        dlog("ADT %s %s: %s\n", path, prop, v ? "not a u32 list" : "absent");
        return;
    }
    dlog("ADT %s %s:", path, prop);
    for (u32 i = 0; i < len / 4 && i < 32; i++) {
        u32 x;
        memcpy(&x, &v[i], sizeof(x));
        printf(" %u", x);
    }
    printf("%s\n", len / 4 > 32 ? " ..." : "");
}

static void dcp6_describe_str(int node, const char *path, const char *prop)
{
    u32 len = 0;
    const char *s = adt_getprop(adt, node, prop, &len);
    if (!s || !len) {
        dlog("ADT %s %s: absent\n", path, prop);
        return;
    }
    /* NUL-separated lists are shown with ',' */
    char buf[96];
    u32 n = len < sizeof(buf) - 1 ? len : sizeof(buf) - 1;
    for (u32 i = 0; i < n; i++)
        buf[i] = s[i] ? s[i] : ',';
    while (n && buf[n - 1] == ',')
        n--;
    buf[n] = 0;
    dlog("ADT %s %s: \"%s\"%s\n", path, prop, buf, len > sizeof(buf) - 1 ? " ..." : "");
}

static void dcp6_describe_u64(int node, const char *path, const char *prop)
{
    u64 v;
    if (dcp6_adt_u64(node, prop, &v))
        dlog("ADT %s %s: absent\n", path, prop);
    else
        dlog("ADT %s %s: 0x%lx\n", path, prop, v);
}

/* Property names, eight per line, each line with the log prefix */
static void dcp6_describe_names(int node, const char *path)
{
    int n = 0;
    ADT_FOREACH_PROPERTY(adt, node, prop)
    {
        if (n % 8 == 0)
            dlog("ADT %s properties:", path);
        printf(" %s", prop->name);
        if (++n % 8 == 0)
            printf("\n");
    }
    if (n % 8)
        printf("\n");
}

/* Text: printable characters, NUL-terminated, NULs only between non-empty strings */
static bool dcp6_is_text(const u8 *v, u32 len)
{
    if (len < 2 || !v[0] || v[len - 1])
        return false;
    for (u32 i = 0; i + 1 < len; i++) {
        if (!v[i] ? !v[i + 1] : (v[i] < 0x20 || v[i] > 0x7e))
            return false;
    }
    return true;
}

/*
 * One ADT property: its size and, if it is at most `max` bytes, its value as little-endian u32
 * words (or bytes, for a length that is not a multiple of 4), followed by the text if it is text
 */
static void dcp6_describe_bytes(const char *path, const char *name, const u8 *v, u32 len, u32 max)
{
    dlog("ADT %s %s: %u bytes", path, name, len);
    if (!len || len > max || len > DCP6_VALUE_MAX) {
        printf("\n");
        return;
    }
    printf(",");
    if (len % 4 == 0) {
        for (u32 i = 0; i < len; i += 4) {
            u32 x;
            memcpy(&x, v + i, sizeof(x));
            printf(" 0x%x", x);
        }
    } else {
        printf(" ");
        for (u32 i = 0; i < len; i++)
            printf("%02x", v[i]);
    }
    if (dcp6_is_text(v, len)) {
        char text[DCP6_VALUE_MAX];
        for (u32 i = 0; i + 1 < len; i++)
            text[i] = v[i] ? v[i] : ',';
        text[len - 1] = 0;
        printf(" \"%s\"", text);
    }
    printf("\n");
}

static void dcp6_describe_value(int node, const char *path, const char *name, u32 max)
{
    u32 len = 0;
    const u8 *v = adt_getprop(adt, node, name, &len);
    if (!v)
        dlog("ADT %s %s: absent\n", path, name);
    else
        dcp6_describe_bytes(path, name, v, len, max);
}

/*
 * The PMGR devices that `g` depends on: its parents, their parents and so on, breadth first, at
 * most DCP6_PS_MAX of them. ADT and PMGR table only.
 */
static void dcp6_describe_parents(const struct pmgr_gate *g)
{
    u16 ids[DCP6_PS_MAX];
    int n = 0, more = 0;

    /* Pass 0 takes g's parents, pass k the parents of ids[k - 1]; n never exceeds DCP6_PS_MAX */
    for (int pass = 0; pass <= n; pass++) {
        const u16 *parent = g->parent;
        struct pmgr_gate p;
        if (pass > 0) {
            if (pmgr_device_gate(g->die, ids[pass - 1], &p) < 0 || !p.found)
                continue;
            parent = p.parent;
        }
        for (int k = 0; k < 2; k++) {
            bool seen = !parent[k] || parent[k] == g->id;
            for (int j = 0; j < n && !seen; j++)
                seen = ids[j] == parent[k];
            if (seen)
                continue;
            if (n < DCP6_PS_MAX)
                ids[n++] = parent[k];
            else
                more = 1;
        }
    }
    for (int j = 0; j < n; j++) {
        struct pmgr_gate p;
        printf("%s", j ? ", " : "; parents ");
        if (pmgr_device_gate(g->die, ids[j], &p) < 0 || !p.found)
            printf("0x%x (not a PMGR device)", ids[j]);
        else if (p.virt)
            printf("%.16s (virtual)", p.name);
        else
            printf("%.16s 0x%lx", p.name, p.psreg);
    }
    if (more)
        printf(", ...");
}

/*
 * Every entry of the clock-gates or power-gates list of an ADT node, resolved through the ADT's
 * PMGR table: the entry, the device's name, its power state register (or that it is virtual) and
 * the devices it depends on. ADT and PMGR table only: no register is read here.
 */
static void dcp6_describe_gates(const char *path, const char *prop)
{
    for (u32 i = 0; i < DCP6_GATES_MAX; i++) {
        struct pmgr_gate g;
        if (pmgr_adt_gate(path, prop, i, &g) < 0)
            break;
        dlog("ADT %s %s[%u]: 0x%x", path, prop, i, g.entry);
        if (!g.found) {
            printf(" not a PMGR device\n");
            continue;
        }
        if (g.virt)
            printf(" %.16s, virtual", g.name);
        else if (g.psreg)
            printf(" %.16s, power state 0x%lx", g.name, g.psreg);
        else
            printf(" %.16s, no power state register", g.name);
        dcp6_describe_parents(&g);
        printf("\n");
    }
}

/* compatible, every reg (translated), interrupts, clock-gates and power-gates (resolved) */
static int dcp6_describe_node(const char *path)
{
    int p[8];
    int node = adt_path_offset_trace(adt, path, p);
    if (node < 0) {
        dlog("ADT %s: absent\n", path);
        return -1;
    }
    dcp6_describe_str(node, path, "compatible");
    for (int i = 0; i < 16; i++) {
        u64 a, s;
        if (adt_get_reg(adt, p, "reg", i, &a, &s) < 0)
            break;
        dlog("ADT %s reg[%d]: 0x%lx+0x%lx\n", path, i, a, s);
    }
    if (adt_getprop(adt, node, "interrupts", NULL))
        dcp6_describe_u32s(node, path, "interrupts");
    dcp6_describe_gates(path, "clock-gates");
    dcp6_describe_gates(path, "power-gates");
    return node;
}

/*
 * The panel properties of /arm-io/disp0 and the small properties of /arm-io/dcp: values of the
 * small ones, sizes only of the tables
 */
static void dcp6_describe_panel(void)
{
    static const char *const disp0_values[] = {
        "dot-pitch",   "display-default-color", "max-scaling-ratio", "color-accuracy-index",
        "KSF_version",
    };
    static const char *const disp0_sizes[] = {
        "display-timing-info",
        "temperature-compensation",
        "bics-param-set",
    };
    static const char *const dcp_values[] = {"hdcp-channels", "role", "iop-version"};
    static const char dp_switch[] = "dp-switch-";

    int node = adt_path_offset(adt, "/arm-io/disp0");
    if (node >= 0) {
        for (size_t i = 0; i < ARRAY_SIZE(disp0_values); i++)
            dcp6_describe_value(node, "/arm-io/disp0", disp0_values[i], DCP6_VALUE_MAX);
        for (size_t i = 0; i < ARRAY_SIZE(disp0_sizes); i++)
            dcp6_describe_value(node, "/arm-io/disp0", disp0_sizes[i], 0);
    }
    node = adt_path_offset(adt, "/arm-io/dcp");
    if (node >= 0) {
        for (size_t i = 0; i < ARRAY_SIZE(dcp_values); i++)
            dcp6_describe_value(node, "/arm-io/dcp", dcp_values[i], DCP6_VALUE_MAX);
        ADT_FOREACH_PROPERTY(adt, node, prop)
        {
            if (!strncmp(prop->name, dp_switch, sizeof(dp_switch) - 1))
                dcp6_describe_bytes("/arm-io/dcp", prop->name, prop->value, prop->size,
                                    DCP6_VALUE_MAX);
        }
        dcp6_describe_value(node, "/arm-io/dcp", "audio", 0);
    }
}

/*
 * The values the T6030 PMP export (dt_fill_pmp() in kboot.c) passes, read the same way: board-id
 * and dram-vendor-id of /chosen, and every property of iop-pmp-nub, with its value if it is at
 * most 16 bytes. Logged only: nothing is passed to the OS for this SoC.
 */
static void dcp6_describe_pmp(void)
{
    const char *path = "/arm-io/pmp/iop-pmp-nub";

    int chosen = adt_path_offset(adt, "/chosen");
    if (chosen >= 0) {
        dcp6_describe_value(chosen, "/chosen", "board-id", DCP6_PMP_VALUE);
        dcp6_describe_value(chosen, "/chosen", "dram-vendor-id", DCP6_PMP_VALUE);
    }
    int nub = adt_path_offset(adt, path);
    if (nub < 0) {
        nub = adt_path_offset(adt, "/arm-io/pmp0/iop-pmp0-nub");
        if (nub >= 0)
            path = "/arm-io/pmp0/iop-pmp0-nub";
    }
    if (nub < 0) {
        dlog("ADT %s: absent\n", path);
        return;
    }
    dlog("ADT %s: %d properties\n", path, adt_get_property_count(adt, nub));
    ADT_FOREACH_PROPERTY(adt, nub, prop)
    {
        dcp6_describe_bytes(path, prop->name, prop->value, prop->size, DCP6_PMP_VALUE);
    }
}

static void dcp6_describe_dart(const char *path)
{
    int node = dcp6_describe_node(path);
    if (node < 0)
        return;
    dcp6_describe_u64(node, path, "vm-base");
    dcp6_describe_u64(node, path, "vm-size");
    for (int sid = 0; sid < dcp6_streams(); sid++) {
        char prop[24];
        u64 lo, hi;
        snprintf(prop, sizeof(prop), "pt-region-%d", sid);
        if (!dcp6_adt_u64_pair(node, prop, &lo, &hi))
            dlog("ADT %s %s: 0x%lx..0x%lx\n", path, prop, lo, hi);
    }
}

static void dcp6_describe_segs(const char *path)
{
    int nub = adt_path_offset(adt, path);
    if (nub < 0) {
        dlog("ADT %s: absent\n", path);
        return;
    }
    dcp6_describe_str(nub, path, "uuid");
    u32 v;
    dlog("ADT %s pre-loaded: %d, running: %d\n", path,
         dcp6_adt_u32(nub, "pre-loaded", &v) ? -1 : (int)v,
         dcp6_adt_u32(nub, "running", &v) ? -1 : (int)v);
    dcp6_describe_str(nub, path, "segment-names");

    u32 len = 0;
    const struct adt_segment_ranges *seg = adt_getprop(adt, nub, "segment-ranges", &len);
    if (!seg || len % sizeof(*seg)) {
        dlog("ADT %s segment-ranges: absent or not whole entries (len %u)\n", path, len);
        return;
    }
    for (u32 i = 0; i < len / sizeof(*seg) && i < DCP6_SEGS_MAX; i++) {
        struct adt_segment_ranges r;
        memcpy(&r, &seg[i], sizeof(r));
        dlog("ADT %s segment %u: phys 0x%lx iova 0x%lx remap 0x%lx size 0x%x flags 0x%x\n", path, i,
             r.phys, r.iova, r.remap, r.size, r.unk);
    }
}

/*
 * The ADT values a device tree and a handoff for this SoC need, for the serial console. Read
 * only, ADT memory only: no device is accessed here.
 */
/*
 * The release of the handed-over firmware: the one whose coprocessor images the OS iBoot loaded
 * (firmware_os_components()), which is what the handoff was checked against. A J616s on 26.7.1
 * runs the 26.6.2 DCP images, and the kernel's desktop IOMFB admits that release only, as both
 * apple,firmware-version and apple,firmware-compat.
 */
static const struct fw_version_info *dcp6_fw_release(void)
{
    return &fw_versions[firmware_os_components()];
}

static __attribute__((noinline)) void dcp6_describe(void)
{
    static const char *const nodes[] = {
        "/arm-io/dcp",      "/arm-io/disp0", "/arm-io/dcpext", "/arm-io/dcpext0",
        "/arm-io/dispext0", "/arm-io/pmp",   "/arm-io/pmp0",   "/arm-io/smc",
    };
    static const char *const darts[] = {
        "/arm-io/dart-dcp",     "/arm-io/dart-disp0",    "/arm-io/dart-dcpext",
        "/arm-io/dart-dcpext0", "/arm-io/dart-dispext0", "/arm-io/dart-pmp",
        "/arm-io/dart-pmp0",
    };
    static const char *const nubs[] = {
        DCP6_NUB,
        "/arm-io/dcpext/iop-dcpext-nub",
        "/arm-io/dcpext0/iop-dcpext0-nub",
        "/arm-io/pmp/iop-pmp-nub",
        "/arm-io/pmp0/iop-pmp0-nub",
    };

    dlog("dry run: ADT description follows\n");
    for (size_t i = 0; i < ARRAY_SIZE(nodes); i++)
        dcp6_describe_node(nodes[i]);
    for (size_t i = 0; i < ARRAY_SIZE(darts); i++)
        dcp6_describe_dart(darts[i]);
    for (size_t i = 0; i < ARRAY_SIZE(nubs); i++)
        dcp6_describe_segs(nubs[i]);
    dcp6_describe_pmp();

    int node = adt_path_offset(adt, "/arm-io/disp0");
    if (node >= 0)
        dcp6_describe_names(node, "/arm-io/disp0");
    node = adt_path_offset(adt, "/arm-io/dcp");
    if (node >= 0)
        dcp6_describe_names(node, "/arm-io/dcp");
    dcp6_describe_panel();

    u64 vram;
    if (dcp6_adt_reg("/vram", 0, &vram))
        dlog("ADT /vram: absent\n");
    else
        dlog("ADT /vram reg[0]: 0x%lx; boot framebuffer 0x%lx\n", vram, kboot_fb_base());
    dlog("usable RAM 0x%lx+0x%lx; %zu memory carveouts\n", kboot_ram_base(), kboot_ram_size(),
         mcc_carveout_count);
    dlog("dry run: ADT description ends\n");
}

/* ---- DCP CPU state, DART lock state, dart-dcp lock ---- */

/* A power state is on: actually on, or targeted on with automatic power management */
static bool dcp6_ps_on(u32 ps)
{
    return FIELD_GET(PMGR_PS_ACTUAL, ps) == PMGR_PS_ACTIVE ||
           (FIELD_GET(PMGR_PS_TARGET, ps) == PMGR_PS_ACTIVE && (ps & PMGR_AUTO_ENABLE));
}

struct dcp6_ps {
    u64 addr;
    const char *name;
};

/* Add g's power state register, or, for a virtual device, those of its nearest real parents */
static int dcp6_ps_add(struct dcp6_ps *ps, int *n, const struct pmgr_gate *g, int depth)
{
    if (!g->found)
        return -1;
    if (!g->virt) {
        if (!g->psreg)
            return -1;
        for (int i = 0; i < *n; i++)
            if (ps[i].addr == g->psreg)
                return 0;
        if (*n >= DCP6_PS_MAX)
            return -1;
        ps[(*n)++] = (struct dcp6_ps){g->psreg, g->name};
        return 0;
    }
    if (depth >= DCP6_GATE_DEPTH)
        return -1;
    for (int k = 0; k < 2; k++) {
        struct pmgr_gate p;
        if (!g->parent[k])
            continue;
        if (pmgr_device_gate(g->die, g->parent[k], &p) < 0 || dcp6_ps_add(ps, n, &p, depth + 1))
            return -1;
    }
    return 0;
}

/*
 * The display power state from the ADT: the power state registers that the clock-gates of
 * /arm-io/dcp resolve to through the ADT's PMGR table, a virtual device by its nearest real
 * parents. Returns how many, or -1 if an entry does not resolve or none has a register.
 */
static int dcp6_adt_ps(struct dcp6_ps *ps)
{
    int n = 0;
    for (u32 i = 0; i < DCP6_GATES_MAX; i++) {
        struct pmgr_gate g;
        if (pmgr_adt_gate("/arm-io/dcp", "clock-gates", i, &g) < 0)
            break;
        if (dcp6_ps_add(ps, &n, &g, 0))
            bail("ADT /arm-io/dcp clock-gates[%u] 0x%x does not resolve to PMGR power states, not "
                 "touching the DCP\n",
                 i, g.entry);
    }
    if (!n)
        bail("no ADT /arm-io/dcp clock-gate has a PMGR power state, not touching the DCP\n");
    return n;
}

/*
 * Read (only) every display power state register the ADT names. The DCP and its DARTs are only
 * accessed if all of them are on.
 */
static int dcp6_adt_power_on(void)
{
    struct dcp6_ps ps[DCP6_PS_MAX];
    u32 val[DCP6_PS_MAX];
    bool all_on = true, dt_same = false;

    int n = dcp6_adt_ps(ps);
    if (n < 0)
        return -1;

    int g = dcp6_guard_begin();
    for (int i = 0; i < n; i++)
        val[i] = read32(ps[i].addr);
    if (dcp6_guard_end(g))
        bail("reading the display power state faulted, not touching the DCP\n");

    for (int i = 0; i < n; i++) {
        bool on = dcp6_ps_on(val[i]);
        dlog("display power state (ADT /arm-io/dcp): %.16s 0x%lx = 0x%x, %s\n", ps[i].name,
             ps[i].addr, val[i], on ? "on" : "NOT on");
        all_on &= on;
        dt_same |= ps[i].addr == dcp6.soc->pmgr_disp_cpu;
    }
    if (dcp6.soc->pmgr_disp_cpu)
        dlog("open PMGR DT display CPU state 0x%lx: %s\n", dcp6.soc->pmgr_disp_cpu,
             dt_same ? "the same register" : "NOT one of these");
    if (!all_on)
        bail("display power domain not active, not touching the DCP\n");
    return 0;
}

/* Dry run: the DART streams in use, read only */
static void dcp6_describe_streams(const char *what, u64 base)
{
    u32 tcr[DART_STREAMS_MAX], ttbr[DART_STREAMS_MAX];

    int g = dcp6_guard_begin();
    for (int sid = 0; sid < dcp6_streams(); sid++) {
        tcr[sid] = read32(base + DART_T8110_TCR(sid));
        ttbr[sid] = read32(base + DART_T8110_TTBR(sid));
    }
    if (dcp6_guard_end(g)) {
        dlog("%s: reading the stream registers faulted\n", what);
        return;
    }
    for (int sid = 0; sid < dcp6_streams(); sid++)
        if (tcr[sid] || ttbr[sid])
            dlog_debug("%s SID %d: TCR 0x%x TTBR 0x%x\n", what, sid, tcr[sid], ttbr[sid]);
}

/* Sets dart-dcp's PROTECT_TTBR_TCR (prot: PROTECT as read), which stays set until reset */
static bool dcp6_lock_dcp(u32 prot)
{
    int g = dcp6_guard_begin();
    write32(dcp6.dart_dcp + DART_T8110_PROTECT, prot | DART_T8110_PROTECT_TTBR_TCR);
    u32 after = read32(dcp6.dart_dcp + DART_T8110_PROTECT);
    if (dcp6_guard_end(g) || !(after & DART_T8110_PROTECT_TTBR_TCR)) {
        dlog("locking dart-dcp failed (PROTECT 0x%x)\n", after);
        return false;
    }
    dcp6.dcp_locked = true;
    dlog("dart-dcp locked (PROTECT 0x%x)\n", after);
    return true;
}

static void dcp6_check_hw(void)
{
    const struct dcp_soc *soc = dcp6.soc;
    u64 coproc, dart_dcp, dart_disp;
    int node = adt_path_offset(adt, "/arm-io/dart-dcp");
    int node2 = adt_path_offset(adt, "/arm-io/dart-disp0");

    if (node < 0 || node2 < 0 || !adt_is_compatible(adt, node, "dart,t8110") ||
        !adt_is_compatible(adt, node2, "dart,t8110") || dcp6_adt_reg("/arm-io/dcp", 0, &coproc) ||
        dcp6_adt_reg("/arm-io/dart-dcp", 0, &dart_dcp) ||
        dcp6_adt_reg("/arm-io/dart-disp0", 0, &dart_disp) || !dcp6_addr_is(coproc, soc->coproc) ||
        !dcp6_addr_is(dart_dcp, soc->dart_dcp) || !dcp6_addr_is(dart_disp, soc->dart_disp)) {
        dlog("ADT dcp/dart-dcp/dart-disp0 not as expected, not touching them\n");
        return;
    }
    dcp6.coproc = coproc;
    dcp6.dart_dcp = dart_dcp;
    dcp6.dart_disp = dart_disp;

    /*
     * The DCP blocks are only accessed while the display power domain is on: actually on, or
     * targeted on with automatic power management (which ungates on access)
     */
    int g;
    if (soc->adt_psreg) {
        if (dcp6_adt_power_on())
            return;
    } else {
        g = dcp6_guard_begin();
        u32 ps = read32(soc->pmgr_disp_cpu);
        bool on = dcp6_ps_on(ps);
        if (dcp6_guard_end(g) || !on) {
            dlog("display power domain not active (0x%x), not touching the DCP\n", ps);
            return;
        }
    }

    g = dcp6_guard_begin();
    u32 ctl = read32(dcp6.coproc + ASC_CPU_CONTROL);
    u32 status = read32(dcp6.coproc + ASC_CPU_STATUS);
    u32 prot_dcp = read32(dcp6.dart_dcp + DART_T8110_PROTECT);
    u32 prot_disp = read32(dcp6.dart_disp + DART_T8110_PROTECT);
    if (dcp6_guard_end(g)) {
        dlog("reading the DCP/DART registers faulted, not touching them again\n");
        return;
    }

    dcp6.mmio_ok = true;
    dcp6.dcp_running = ctl & ASC_CPU_CONTROL_RUN;
    dcp6.disp_locked = prot_disp & DART_T8110_PROTECT_TTBR_TCR;
    dlog("CPU_CONTROL 0x%x (%s) STATUS 0x%x; PROTECT dart-dcp 0x%x dart-disp0 0x%x\n", ctl,
         dcp6.dcp_running ? "running" : "NOT running", status, prot_dcp, prot_disp);

    if (soc->describe || soc->log_streams) {
        dcp6_describe_streams("dart-dcp", dcp6.dart_dcp);
        dcp6_describe_streams("dart-disp0", dcp6.dart_disp);
    }

    if (prot_dcp & DART_T8110_PROTECT_TTBR_TCR) {
        dcp6.dcp_locked = true;
        return;
    }
    if (!dcp6.dcp_running) {
        dlog("DCP not running, leaving dart-dcp unlocked\n");
        return;
    }
    const struct dcp_fw *fw = dcp6.fw;
    bool have_image = fw ? (fw->uuid || fw->any_uuid) : (soc->uuid || soc->any_uuid);
    if (!have_image) {
        dlog("dry run: no %s DCP firmware image is pinned, leaving dart-dcp unlocked\n", soc->name);
        return;
    }
    if (!soc->always) {
        /* The lock stays until reset: only a handoff that passed every check sets it */
        dcp6.lock_due = true;
        dlog("dart-dcp left unlocked until the handoff's checks pass\n");
        return;
    }
    dcp6_lock_dcp(prot_dcp);
}

/* The lock for a handoff whose checks all passed: PROTECT is read again, then set if needed */
static bool dcp6_lock_now(void)
{
    int g = dcp6_guard_begin();
    u32 prot = read32(dcp6.dart_dcp + DART_T8110_PROTECT);
    if (dcp6_guard_end(g)) {
        dlog("reading dart-dcp PROTECT faulted, not locking it\n");
        return false;
    }
    dcp6.lock_due = false;
    if (prot & DART_T8110_PROTECT_TTBR_TCR) {
        dcp6.dcp_locked = true;
        return true;
    }
    return dcp6_lock_dcp(prot);
}

/* ---- firmware segments of the internal DCP ---- */

/* The /chosen/carveout-memory-map region-id-N that is exactly base+size, or -1 */
static int dcp6_find_carveout(int cmap, u64 base, u64 size)
{
    int id = -1, found = 0;

    ADT_FOREACH_PROPERTY(adt, cmap, prop)
    {
        static const char prefix[] = "region-id-";
        u64 v[2];
        if (strncmp(prop->name, prefix, sizeof(prefix) - 1) || prop->size != sizeof(v))
            continue;
        memcpy(v, prop->value, sizeof(v));
        if (v[0] != base || v[1] != size)
            continue;
        const char *d = prop->name + sizeof(prefix) - 1;
        int n = 0, digits = 0;
        while (*d >= '0' && *d <= '9' && digits < 5) {
            n = n * 10 + (*d++ - '0');
            digits++;
        }
        if (!digits || *d)
            continue;
        id = n;
        found++;
    }
    return found == 1 ? id : -1;
}

/*
 * The panel layout has exactly one text, one __DATA and one __OS_LOG segment and uses heap
 * segments for everything else, including the framebuffer at /vram. Every segment except
 * __OS_LOG must match exactly one carveout. The carveout ID names each ordinary heap.
 */
static int dcp6_derive_segs(const struct adt_segment_ranges *seg, int n, const char *names,
                            u32 names_len, int cmap)
{
    int text = -1, data = -1, oslog = -1, vram_seg = -1;
    u64 vram;

    if (dcp6_adt_reg("/vram", 0, &vram))
        bail("no /vram\n");
    int vram_path[8];
    if (adt_path_offset_trace(adt, "/vram", vram_path) < 0 ||
        adt_get_reg(adt, vram_path, "reg", 0, &dcp6.vram, &dcp6.vram_size))
        bail("no /vram size\n");

    for (int i = 0; i < n; i++) {
        struct adt_segment_ranges r;
        struct dcp6_seg_def *d = &dcp6.derived[i];

        memcpy(&r, &seg[i], sizeof(r));
        d->region_id = -1;
        d->compat = "apple,asc-mem";
        switch (r.unk) {
            case SEG_FLAGS_TEXT:
                if (text >= 0)
                    bail("dcp segments %d and %d both have text flags\n", text, i);
                text = i;
                d->node = "dcp-text";
                d->name = "asc-firmware";
                break;
            case SEG_FLAGS_DATA:
                if (data >= 0 || !dcp6_seg_name_is(names, names_len, i, "__DATA"))
                    bail("dcp segment %d: data flags, but not the only __DATA\n", i);
                data = i;
                d->node = "dcp-data";
                d->name = "dcp_data";
                break;
            case SEG_FLAGS_OSLOG:
                if (oslog >= 0 || !dcp6_seg_name_is(names, names_len, i, "__OS_LOG"))
                    bail("dcp segment %d: __OS_LOG flags, but not the only __OS_LOG\n", i);
                oslog = i;
                d->node = DCP6_OSLOG_NODE;
                d->name = "os_log";
                d->compat = NULL;
                break;
            case SEG_FLAGS_HEAP:
                if (r.phys == vram) {
                    if (vram_seg >= 0)
                        bail("dcp segments %d and %d are both /vram\n", vram_seg, i);
                    vram_seg = i;
                    d->node = "framebuffer";
                    d->name = "framebuffer";
                    d->compat = "framebuffer";
                }
                break;
            default:
                bail("dcp segment %d has flags 0x%x, not text, data, heap or __OS_LOG\n", i, r.unk);
        }
        if (r.unk == SEG_FLAGS_OSLOG)
            continue;
        d->region_id = dcp6_find_carveout(cmap, r.phys, ALIGN_UP((u64)r.size, SZ_16K));
        if (d->region_id < 0)
            bail("dcp segment %d 0x%lx+0x%x is not exactly one carveout\n", i, r.phys, r.size);
        if (r.unk == SEG_FLAGS_HEAP && i != vram_seg) {
            char *node = dcp6.derived_names[i][0], *name = dcp6.derived_names[i][1];
            snprintf(node, DCP6_DEF_LEN, "dcp-seg%u", (unsigned)i % 100);
            snprintf(name, DCP6_DEF_LEN, "region%u", (unsigned)d->region_id % 100000);
            d->node = node;
            d->name = name;
        }
    }
    if (text < 0 || data < 0 || oslog < 0)
        bail("dcp segments lack text, __DATA or __OS_LOG\n");
    /*
     * With no panel, iBoot runs the internal DCP without scanning anything out: its boot
     * framebuffer at /vram is a dummy outside the firmware's segments.
     */
    if (vram_seg < 0 && !dcp6.no_panel)
        bail("no dcp segment is /vram\n");
    if (vram_seg < 0)
        dlog("no panel: no dcp segment is /vram; the boot framebuffer stays the display's\n");

    dcp6.nsegs = n;
    dcp6.seg_text = text;
    dcp6.seg_oslog = oslog;
    dcp6.seg_vram = vram_seg;
    for (int i = 0; i < n; i++) {
        if (i == oslog)
            dlog_debug("dcp segment %d: %s, physical buffer\n", i, dcp6.derived[i].name);
        else
            dlog_debug("dcp segment %d: %s, region-id-%d\n", i, dcp6.derived[i].name,
                       dcp6.derived[i].region_id);
    }
    return 0;
}

/*
 * The DVA windows of dart-dcp and dart-disp0: the SoC's, or, for an SoC without one, each DART's
 * ADT vm-base/vm-size, which must lie in one alias of the 36-bit DVA space that two-level tables
 * of 16K pages cover.
 */
static int dcp6_get_vm(void)
{
    static const char *const darts[2] = {"/arm-io/dart-dcp", "/arm-io/dart-disp0"};
    const struct dcp_soc *soc = dcp6.soc;

    for (int k = 0; k < 2; k++) {
        if (soc->vm_size) {
            dcp6.vm_base[k] = soc->vm_base;
            dcp6.vm_size[k] = soc->vm_size;
            continue;
        }
        u64 base, size;
        int node = adt_path_offset(adt, darts[k]);
        if (node < 0 || dcp6_adt_u64(node, "vm-base", &base) ||
            dcp6_adt_u64(node, "vm-size", &size))
            bail("%s: no vm-base/vm-size\n", darts[k]);
        if (!size || ((base | size) & (SZ_16K - 1)) || (base & DART_DVA_MASK) + size < size ||
            (base & DART_DVA_MASK) + size > DART_DVA_MASK + 1)
            bail("%s: vm-base 0x%lx vm-size 0x%lx is not one 36-bit DVA window\n", darts[k], base,
                 size);
        dcp6.vm_base[k] = base;
        dcp6.vm_size[k] = size;
    }
    dcp6.vm_ok = true;
    return 0;
}

static int dcp6_get_segs(void)
{
    int nub = adt_path_offset(adt, DCP6_NUB);
    if (nub < 0)
        bail("no %s\n", DCP6_NUB);

    u32 len = 0, names_len = 0;
    const struct adt_segment_ranges *seg = adt_getprop(adt, nub, "segment-ranges", &len);
    const char *names = adt_getprop(adt, nub, "segment-names", &names_len);
    if (!seg || !len || len % sizeof(*seg) || len > DCP6_SEGS_MAX * sizeof(*seg) || !names)
        bail("dcp segment-ranges missing or not 1 to %d entries (len %u)\n", DCP6_SEGS_MAX, len);

    u64 dram_base, dram_size;
    if (dcp6_dram(&dram_base, &dram_size))
        return -1;
    u64 ram_min = kboot_ram_base();
    u64 ram_max = kboot_ram_base() + kboot_ram_size();

    int cmap = adt_path_offset(adt, "/chosen/carveout-memory-map");
    if (cmap < 0)
        bail("no /chosen/carveout-memory-map\n");

    if (dcp6_derive_segs(seg, len / sizeof(*seg), names, names_len, cmap))
        return -1;
    if (!dcp6.vm_ok && dcp6_get_vm())
        return -1;

    for (int i = 0; i < dcp6.nsegs; i++) {
        struct adt_segment_ranges r;
        struct dcp6_seg *s = &dcp6.segs[i];

        memcpy(&r, &seg[i], sizeof(r));
        s->phys = r.phys;
        s->size = ALIGN_UP((u64)r.size, SZ_16K);
        s->remap = r.remap;
        s->flags = r.unk;

        if (!r.size || s->size > DCP6_SEG_MAX_SIZE || (s->phys & (SZ_16K - 1)) ||
            s->phys < dram_base || s->phys + s->size < s->phys ||
            s->phys + s->size > dram_base + dram_size)
            bail("bad dcp segment %d 0x%lx+0x%x\n", i, s->phys, r.size);

        if (i == dcp6.seg_oslog) {
            if (s->remap != s->phys)
                bail("dcp __OS_LOG remap 0x%lx is not physical\n", s->remap);
        } else {
            /* A DVA in dart-dcp's window, which is one alias of the 36-bit space */
            u64 vm_base = dcp6.vm_base[VM_DCP], vm_end = vm_base + dcp6.vm_size[VM_DCP];
            if (s->remap < vm_base || (s->remap & (SZ_16K - 1)) || s->remap + s->size < s->remap ||
                s->remap + s->size > vm_end ||
                (s->remap & ~DART_DVA_MASK) != (vm_base & ~DART_DVA_MASK))
                bail("dcp segment %d remap 0x%lx is not a DART alias address\n", i, s->remap);
            /* carveouts are outside the RAM the OS gets */
            if (!(s->phys + s->size <= ram_min || s->phys >= ram_max))
                bail("dcp segment %d 0x%lx+0x%lx is in usable RAM\n", i, s->phys, s->size);
            if (dcp6_carveout_conflict(s->phys, s->size, "dcp segment"))
                return -1;
        }

        for (int j = 0; j < i; j++) {
            if (dcp6_overlaps(s->phys, s->size, dcp6.segs[j].phys, dcp6.segs[j].size))
                bail("dcp segments %d and %d overlap\n", j, i);
            if (i != dcp6.seg_oslog && j != dcp6.seg_oslog &&
                dcp6_overlaps(s->remap, s->size, dcp6.segs[j].remap, dcp6.segs[j].size))
                bail("dcp segments %d and %d overlap in DVA space\n", j, i);
        }
    }

    /* The framebuffer segment is /vram, where iBoot's boot framebuffer lives */
    u64 vram;
    if (dcp6.seg_vram < 0)
        return 0;
    const struct dcp6_seg *fb = &dcp6.segs[dcp6.seg_vram];
    if (dcp6_adt_reg("/vram", 0, &vram) || vram != fb->phys || kboot_fb_base() < fb->phys ||
        kboot_fb_base() >= fb->phys + fb->size)
        bail("/vram or the boot framebuffer is not dcp segment %d\n", dcp6.seg_vram);

    return 0;
}

/* ---- read-only page-table walk ---- */

static int dcp6_seg_of(u64 phys)
{
    for (int i = 0; i < dcp6.nsegs; i++)
        if (phys >= dcp6.segs[i].phys && phys < dcp6.segs[i].phys + dcp6.segs[i].size)
            return i;
    return -1;
}

/* Record one valid PTE. Runs are contiguous in DVA and PA, and never span two segments. */
static int dcp6_run_add(struct dcp6_sid *s, u64 dva, u64 pa)
{
    int seg = dcp6_seg_of(pa);
    /* No panel: the display stream may map iBoot's dummy boot framebuffer; it is not handed over */
    if (seg < 0 && dcp6.seg_vram < 0 && s == &dcp6.sid[1] && pa >= dcp6.vram &&
        pa - dcp6.vram < dcp6.vram_size) {
        s->fb_pages++;
        return 0;
    }
    if (seg < 0)
        bail("%s SID %d maps DVA 0x%lx to 0x%lx, outside the firmware segments\n", s->what, s->sid,
             dva, pa);

    if (s->nruns) {
        struct dcp6_run *r = &s->runs[s->nruns - 1];
        if (r->seg == seg && r->dva + r->size == dva && r->phys + r->size == pa) {
            r->size += DART_PAGE;
            return 0;
        }
    }
    if (s->nruns >= DCP6_MAX_RUNS)
        bail("%s SID %d has too many mappings\n", s->what, s->sid);
    s->runs[s->nruns++] = (struct dcp6_run){dva, pa, DART_PAGE, seg};
    return 0;
}

static int dcp6_walk_inner(struct dcp6_sid *s, u64 base, u64 pt_lo, u64 pt_hi)
{
    u32 tcr = read32(base + DART_T8110_TCR(s->sid));
    u32 ttbr = read32(base + DART_T8110_TTBR(s->sid));

    if (!(tcr & DART_T8110_TCR_TRANSLATE) ||
        (tcr & (DART_T8110_TCR_BYPASS_DART | DART_T8110_TCR_FOUR_LEVEL)) ||
        !(ttbr & DART_T8110_TTBR_VALID))
        bail("%s SID %d: TCR 0x%x TTBR 0x%x not a two-level translation\n", s->what, s->sid, tcr,
             ttbr);

    u64 l1 = (u64)FIELD_GET(DART_T8110_TTBR_ADDR, ttbr) << DART_T8110_TTBR_SHIFT;
    if (l1 < pt_lo || l1 + DART_PAGE > pt_hi)
        bail("%s SID %d: L1 table 0x%lx outside pt-region 0x%lx..0x%lx\n", s->what, s->sid, l1,
             pt_lo, pt_hi);

    for (u64 i = 0; i < DART_ENTRIES; i++) {
        u64 e1 = read64(l1 + 8 * i);
        if (!(e1 & DART_PTE_VALID))
            continue;
        u64 l2 = (e1 & DART_PTE_ADDR) << DART_PTE_SHIFT;
        if (l2 < pt_lo || l2 + DART_PAGE > pt_hi)
            bail("%s SID %d: L2 table 0x%lx outside pt-region\n", s->what, s->sid, l2);

        for (u64 j = 0; j < DART_ENTRIES; j++) {
            u64 e2 = read64(l2 + 8 * j);
            if (!(e2 & DART_PTE_VALID))
                continue;
            u64 dva = (i << DART_L1_SHIFT) | (j << DART_L2_SHIFT);
            if (dcp6_run_add(s, dva, (e2 & DART_PTE_ADDR) << DART_PTE_SHIFT))
                return -1;
        }
    }
    return 0;
}

/*
 * Walk one stream's page tables. The TTBR/TCR reads and the table reads are guarded, and a table
 * is only read after its address was found inside the ADT pt-region of that stream, which must be
 * a 16K-aligned DRAM range outside usable RAM and outside the protected carveouts.
 */
static int dcp6_walk(struct dcp6_sid *s, const char *adt_dart, int vm, u64 base)
{
    char prop[24];
    u64 pt_lo, pt_hi, vm_base, vm_size;

    s->nruns = 0;
    s->fb_pages = 0;
    int node = adt_path_offset(adt, adt_dart);
    snprintf(prop, sizeof(prop), "pt-region-%d", s->sid);
    if (node < 0 || dcp6_adt_u64_pair(node, prop, &pt_lo, &pt_hi))
        bail("%s: no %s/%s\n", s->what, adt_dart, prop);
    if (dcp6_adt_u64(node, "vm-base", &vm_base) || dcp6_adt_u64(node, "vm-size", &vm_size) ||
        vm_base != dcp6.vm_base[vm] || vm_size != dcp6.vm_size[vm])
        bail("%s: %s vm-base/vm-size not 0x%lx/0x%lx\n", s->what, adt_dart, dcp6.vm_base[vm],
             dcp6.vm_size[vm]);

    u64 dram_base, dram_size;
    u64 ram_min = kboot_ram_base();
    u64 ram_max = kboot_ram_base() + kboot_ram_size();
    if (dcp6_dram(&dram_base, &dram_size))
        return -1;
    if (pt_hi <= pt_lo || pt_hi - pt_lo > DART_PT_MAX_SIZE || ((pt_lo | pt_hi) & (SZ_16K - 1)) ||
        pt_lo < dram_base || pt_hi > dram_base + dram_size ||
        !(pt_hi <= ram_min || pt_lo >= ram_max))
        bail("%s: bad %s 0x%lx..0x%lx\n", s->what, prop, pt_lo, pt_hi);
    if (dcp6_carveout_conflict(pt_lo, pt_hi - pt_lo, prop))
        return -1;

    int g = dcp6_guard_begin();
    int ret = dcp6_walk_inner(s, base, pt_lo, pt_hi);
    if (dcp6_guard_end(g))
        bail("%s SID %d: reading the page tables faulted\n", s->what, s->sid);
    return ret;
}

/*
 * dcp (SID 5) must map exactly the non-log segments, each at its ADT remap address and in full.
 * display (SID 0) and piodma (SID 4) may map only the heap segments (flags 2), each at most once,
 * in full, starting at the segment base, so that one iommu-addresses entry per mapping describes
 * it; the display must map the framebuffer segment.
 */
static int dcp6_check_sid(struct dcp6_sid *s)
{
    bool seen[DCP6_SEGS_MAX] = {false};

    for (int i = 0; i < s->nruns; i++) {
        struct dcp6_run *r = &s->runs[i];
        struct dcp6_seg *g = &dcp6.segs[r->seg];

        if (r->seg == dcp6.seg_oslog)
            bail("%s SID %d maps the __OS_LOG buffer\n", s->what, s->sid);
        if (s != &dcp6.sid[0] && g->flags != SEG_FLAGS_HEAP)
            bail("%s SID %d maps dcp segment %d\n", s->what, s->sid, r->seg);
        if (seen[r->seg])
            bail("%s SID %d maps dcp segment %d twice\n", s->what, s->sid, r->seg);
        seen[r->seg] = true;
        if (r->phys != g->phys || r->size != g->size)
            bail("%s SID %d maps 0x%lx+0x%lx of dcp segment %d (0x%lx+0x%lx)\n", s->what, s->sid,
                 r->phys, r->size, r->seg, g->phys, g->size);
        if (s == &dcp6.sid[0] && r->dva != dcp6_dva(g->remap))
            bail("dcp SID %d maps segment %d at DVA 0x%lx, ADT says 0x%lx\n", s->sid, r->seg,
                 r->dva, g->remap);
    }

    if (s == &dcp6.sid[0]) {
        for (int i = 0; i < dcp6.nsegs; i++)
            if (i != dcp6.seg_oslog && !seen[i])
                bail("dcp SID %d does not map dcp segment %d\n", s->sid, i);
    } else if (s == &dcp6.sid[1] && dcp6.seg_vram >= 0 && !seen[dcp6.seg_vram]) {
        bail("display SID %d does not map the framebuffer\n", s->sid);
    }
    return 0;
}

static void dcp6_dry_run(void)
{
    const struct {
        const char *what;
        int sid;
        const char *dart;
        int vm;
        u64 base;
    } sids[3] = {
        {"dcp", dcp6_sid_dcp(), "/arm-io/dart-dcp", VM_DCP, dcp6.dart_dcp},
        {"display", dcp6_sid_disp(), "/arm-io/dart-disp0", VM_DISP, dcp6.dart_disp},
        {"piodma", dcp6_sid_piodma(), "/arm-io/dart-disp0", VM_DISP, dcp6.dart_disp},
    };

    dcp6.segs_ok = !dcp6_get_segs();
    if (!dcp6.segs_ok || !dcp6.mmio_ok)
        return;

    for (int i = 0; i < 3; i++) {
        struct dcp6_sid *s = &dcp6.sid[i];
        s->what = sids[i].what;
        s->sid = sids[i].sid;
        s->ok = !dcp6_walk(s, sids[i].dart, sids[i].vm, sids[i].base) && !dcp6_check_sid(s);
        if (s->fb_pages)
            dlog("%s SID %d maps %u page(s) of the dummy boot framebuffer; not handed over\n",
                 s->what, s->sid, s->fb_pages);
        if (!s->ok)
            continue;
#ifdef DEBUG
        u64 pages = 0;
        for (int j = 0; j < s->nruns; j++)
            pages += s->runs[j].size / DART_PAGE;
        dlog_debug("%s SID %d: %d mappings, %lu pages, all in firmware segments (", s->what, s->sid,
                   s->nruns, pages);
        for (int j = 0; j < s->nruns; j++)
            dprintf("%s%d@0x%lx", j ? " " : "", s->runs[j].seg, s->runs[j].dva);
        dprintf(")\n");
#endif
    }
}

/* ---- armed: the handoff ---- */

struct dcp6_dt {
    char dcp[DCP6_NAME_LEN * 2];
    char display[DCP6_NAME_LEN * 2];
    char piodma[DCP6_NAME_LEN * 2];
};

static int dcp6_status_disabled(void *dt, int node, const char *what)
{
    const char *status = fdt_getprop(dt, node, "status", NULL);
    if (!status || strcmp(status, "disabled"))
        bail("%s is not status \"disabled\"\n", what);
    return 0;
}

/* Parent of `node` has 2 address and 2 size cells */
static int dcp6_cells_2_2(void *dt, int node, const char *what)
{
    int parent = fdt_parent_offset(dt, node);
    if (parent < 0 || fdt_address_cells(dt, parent) != 2 || fdt_size_cells(dt, parent) != 2)
        bail("%s: parent does not have 2 address and 2 size cells\n", what);
    return 0;
}

/*
 * `iommus` (`len` bytes) = <&dart sid> with a disabled t8110 DART at `base` whose apple,dma-range
 * is the DVA window vm_base+vm_size. Returns the DART's offset.
 */
static int dcp6_check_iommus(void *dt, const fdt32_t *iommus, int len, const char *what, u32 sid,
                             u64 base, u64 vm_base, u64 vm_size)
{
    if (!iommus || len != 2 * sizeof(fdt32_t) || fdt32_ld(&iommus[1]) != sid)
        bail("%s iommus is not <&dart %u>\n", what, sid);

    int dart = fdt_node_offset_by_phandle(dt, fdt32_ld(&iommus[0]));
    if (dart < 0 || fdt_node_check_compatible(dt, dart, "apple,t8110-dart"))
        bail("%s: iommus does not point to a t8110 DART\n", what);

    const fdt32_t *cells = fdt_getprop(dt, dart, "#iommu-cells", &len);
    if (!cells || len != sizeof(fdt32_t) || fdt32_ld(cells) != 1)
        bail("%s: DART #iommu-cells is not 1\n", what);

    const fdt64_t *reg = fdt_getprop(dt, dart, "reg", &len);
    if (dcp6_cells_2_2(dt, dart, what) || !reg || len < (int)(2 * sizeof(fdt64_t)) ||
        fdt64_ld(&reg[0]) != base)
        bail("%s: DART reg is not 0x%lx\n", what, base);

    const fdt32_t *range = fdt_getprop(dt, dart, "apple,dma-range", &len);
    if (!range || len != 4 * sizeof(fdt32_t) ||
        (((u64)fdt32_ld(&range[0]) << 32) | fdt32_ld(&range[1])) != vm_base ||
        (((u64)fdt32_ld(&range[2]) << 32) | fdt32_ld(&range[3])) != vm_size)
        bail("%s: DART apple,dma-range is not <0x%lx 0x%lx>\n", what, vm_base, vm_size);

    if (dcp6_status_disabled(dt, dart, "the DART of the display nodes"))
        return -1;
    return dart;
}

/* As dcp6_check_iommus(), for the iommus of `node` */
static int dcp6_check_iommu(void *dt, int node, const char *what, u32 sid, u64 base, u64 vm_base,
                            u64 vm_size)
{
    int len;
    const fdt32_t *iommus = fdt_getprop(dt, node, "iommus", &len);
    return dcp6_check_iommus(dt, iommus, len, what, sid, base, vm_base, vm_size);
}

/* Node for alias `name`, and its path. Returns the offset or a negative error. */
static int dcp6_alias_path(void *dt, const char *name, char *path, size_t len)
{
    const char *p = fdt_get_alias(dt, name);
    if (!p)
        return -FDT_ERR_NOTFOUND;
    int node = fdt_path_offset(dt, p);
    if (node < 0 || fdt_get_path(dt, node, path, len))
        return -FDT_ERR_BADPATH;
    return node;
}

/*
 * The live ADT of a panel-less M4 Pro (J773s) has no /arm-io/dcp and no /arm-io/disp0 at all,
 * unlike the restore image's: only the external processors, loaded and running.
 */
static bool t6041_dcpext_only(void)
{
    return (dcp6.soc == &dcp_soc_t6041 || dcp6.soc == &dcp_soc_t6041_max) &&
           adt_path_offset(adt, "/arm-io/dcp") < 0 && adt_path_offset(adt, "/arm-io/disp0") < 0 &&
           (adt_path_offset(adt, "/arm-io/dcpext0/iop-dcpext0-nub") >= 0 ||
            adt_path_offset(adt, "/arm-io/dcpext1/iop-dcpext1-nub") >= 0);
}

/*
 * A chip_gate SoC has no board list: a board is eligible when its ADT describes the display block
 * the handoff reads (the DCP, its firmware nub and the display pipe). Every address, segment,
 * stream and power state is then read from the ADT and checked by dcp6_check_hw() and the rest.
 */
static bool dcp6_adt_describes(void)
{
    if (t6041_dcpext_only())
        return true;
    return adt_path_offset(adt, "/arm-io/dcp") >= 0 &&
           adt_path_offset(adt, "/arm-io/dcp/iop-dcp-nub") >= 0 &&
           adt_path_offset(adt, "/arm-io/disp0") >= 0;
}

/* No board list (.boards NULL): every board of the SoC, admitted by the ADT checks */
static bool dcp6_board_ok(void *dt)
{
    if (!dcp6.soc->boards)
        return true;
    for (const char *const *b = dcp6.soc->boards; *b; b++)
        if (!fdt_node_check_compatible(dt, 0, *b))
            return true;
    return false;
}

/* The DT side of the gates: nodes, aliases, cells, iommus, DARTs, status, nothing published yet */
static int dcp6_check_dt(void *dt, struct dcp6_dt *n)
{
    const struct dcp_soc *soc = dcp6.soc;

    if ((!dcp6.fw || dcp6.fw->os_fw != V27_2) && !dcp6_board_ok(dt))
        bail("not a %s device tree\n", soc->boards_desc);
    if (soc->fw25 && !t8122_25g83_board(dt))
        bail(
            "J615 25G83 is experimental: no display handoff without chosen." T8122_25G83_J615_OPT_IN
            "=1\n");

    char p1[sizeof(n->piodma)], p2[sizeof(n->piodma)];
    int dcp = dcp6_alias_path(dt, "dcp", n->dcp, sizeof(n->dcp));
    int disp = dcp6_alias_path(dt, "disp0", n->display, sizeof(n->display));
    int pio1 = dcp6_alias_path(dt, "disp0-piodma", p1, sizeof(p1));
    int pio2 = dcp6_alias_path(dt, "disp0_piodma", p2, sizeof(p2));
    if (dcp < 0 || disp < 0 || (pio1 < 0 && pio2 < 0))
        bail("device tree has no dcp/disp0/disp0-piodma aliases\n");
    if (pio1 >= 0 && pio2 >= 0 && pio1 != pio2)
        bail("disp0-piodma and disp0_piodma aliases differ\n");
    int pio = pio1 >= 0 ? pio1 : pio2;
    memcpy(n->piodma, pio1 >= 0 ? p1 : p2, sizeof(n->piodma));

    if (fdt_node_check_compatible(dt, dcp, soc->dcp_compat) ||
        fdt_node_check_compatible(dt, disp, soc->disp_compat))
        bail("dcp/disp0 are not %s/%s\n", soc->dcp_compat, soc->disp_compat);
    if (fdt_parent_offset(dt, pio) != dcp)
        bail("piodma is not a child of dcp\n");

    if (dcp6_cells_2_2(dt, dcp, "dcp") || dcp6_cells_2_2(dt, disp, "display") ||
        dcp6_cells_2_2(dt, pio, "piodma"))
        return -1;
    int resv = fdt_path_offset(dt, "/reserved-memory");
    if (resv < 0 || fdt_address_cells(dt, resv) != 2 || fdt_size_cells(dt, resv) != 2)
        bail("/reserved-memory missing or not 2+2 cells\n");

    if (dcp6_status_disabled(dt, dcp, "dcp") || dcp6_status_disabled(dt, disp, "display"))
        return -1;
    if (soc->fw25) {
        int len;
        const fdt32_t *compat = fdt_getprop(dt, dcp, "apple,firmware-compat", &len);
        if (!dcp25_selected(dt) || !compat || len != 12 || fdt32_ld(compat) != 26 ||
            fdt32_ld(compat + 1) != 6 || fdt32_ld(compat + 2) != 2 ||
            dcp6_status_disabled(dt, pio, "25G83 piodma"))
            bail("25G83 DT profile/compatibility or PIODMA status is invalid\n");
    }
    int dart_dcp = dcp6_check_iommu(dt, dcp, "dcp", dcp6_sid_dcp(), dcp6.dart_dcp,
                                    dcp6.vm_base[VM_DCP], dcp6.vm_size[VM_DCP]);
    int dart_disp = dcp6_check_iommu(dt, disp, "display", dcp6_sid_disp(), dcp6.dart_disp,
                                     dcp6.vm_base[VM_DISP], dcp6.vm_size[VM_DISP]);
    int dart_pio = dcp6_check_iommu(dt, pio, "piodma", dcp6_sid_piodma(), dcp6.dart_disp,
                                    dcp6.vm_base[VM_DISP], dcp6.vm_size[VM_DISP]);
    if (dart_dcp < 0 || dart_disp < 0 || dart_pio < 0)
        return -1;
    if (dart_disp != dart_pio || dart_dcp == dart_disp)
        bail("display and piodma must share one DART, dcp another\n");

    int len;
    if (dcp6.fw && dcp6.fw->disp0_clocks) {
        const void *clks = fdt_getprop(dt, dcp, "clocks", &len);
        if ((clks && len != sizeof(fdt32_t)) || fdt_getprop(dt, dcp, "clock-names", NULL) ||
            fdt_getprop(dt, dcp, "apple,clock-ids", NULL))
            bail("%s dcp already has firmware clock properties\n", dcp6.fw->os_fw_name);
    }
    const fdt32_t *mbox = fdt_getprop(dt, dcp, "mboxes", &len);
    int mb = mbox && len == sizeof(fdt32_t) ? fdt_node_offset_by_phandle(dt, fdt32_ld(mbox)) : -1;
    if (mb < 0 || dcp6_status_disabled(dt, mb, "the dcp mailbox"))
        bail("dcp mailbox missing or enabled\n");

    const char *const new_props[] = {
        "memory-region",
        "memory-region-names",
        soc->marker,
        "apple,firmware-uuid",
    };
    const int nodes[3] = {dcp, disp, pio};
    for (int i = 0; i < 3; i++)
        for (size_t j = 0; j < ARRAY_SIZE(new_props); j++)
            if (fdt_getprop(dt, nodes[i], new_props[j], NULL))
                bail("%s already has %s\n",
                     i == 0   ? "dcp"
                     : i == 1 ? "display"
                              : "piodma",
                     new_props[j]);
    return 0;
}

/* The ADT and hardware side of the gates */
static int dcp6_check_adt(void)
{
    const struct dcp_soc *soc = dcp6.soc;

    if (chip_id != soc->chip)
        bail("chip 0x%x is not %s\n", chip_id, soc->name);
    if (!dcp6.fw)
        bail("OS firmware %s is not %s\n", os_firmware.string,
             soc->os_fw_name ? soc->os_fw_name : "qualified");

    int nub = adt_path_offset(adt, DCP6_NUB);
    u32 len = 0, preloaded, running;
    const char *uuid = nub < 0 ? NULL : adt_getprop(adt, nub, "uuid", &len);
    if (!dcp6.fw->uuid && !dcp6.fw->any_uuid)
        bail("no %s DCP firmware image is pinned (the ADT names %.40s)\n", soc->name,
             uuid && len ? uuid : "none");
    if (dcp6.fw->any_uuid) {
        if (!dcp6_is_uuid(uuid, len))
            bail("the dcp firmware image has no well-formed ADT uuid\n");
        dlog_debug("dcp firmware image %s, not pinned here: the kernel's board record decides\n",
                   uuid);
    } else if (!uuid || len != strlen(dcp6.fw->uuid) + 1 || memcmp(uuid, dcp6.fw->uuid, len)) {
        bail("dcp firmware is not image %s\n", dcp6.fw->uuid);
    }
    memcpy(dcp6.uuid, uuid, len);
    if (dcp6_adt_u32(nub, "pre-loaded", &preloaded) || preloaded != 1 ||
        dcp6_adt_u32(nub, "running", &running) || running != 1)
        bail("iBoot did not leave the dcp firmware loaded and running\n");

    if (!dcp6.mmio_ok || !dcp6.dcp_running || !(dcp6.dcp_locked || dcp6.lock_due) ||
        !dcp6.disp_locked)
        bail("DCP not running or its DARTs not locked\n");
    if (!dcp6.segs_ok)
        bail("dcp firmware segments not usable\n");
    for (int i = 0; i < 3; i++)
        if (!dcp6.sid[i].ok)
            bail("%s page tables not validated\n", dcp6.sid[i].what);
    return 0;
}

/* Phandle of the node at `path` in dt, adding one if it has none; 0 on failure */
static u32 dcp6_phandle(void *dt, const char *path)
{
    int node = fdt_path_offset(dt, path);
    if (node < 0)
        return 0;
    u32 ph = fdt_get_phandle(dt, node);
    if (ph)
        return ph;
    if (fdt_generate_phandle(dt, &ph))
        return 0;
    node = fdt_path_offset(dt, path);
    if (node < 0 || fdt_setprop_u32(dt, node, "phandle", ph))
        return 0;
    return ph;
}

/* An iommu-addresses entry: the DVA in the alias form `alias_base` gives it */
static int dcp6_append_iommu_addr(void *dt, int node, u32 phandle, u64 alias_base, u64 dva,
                                  u64 size)
{
    fdt32_t tuple[5];
    tuple[0] = cpu_to_fdt32(phandle);
    fdt64_st(&tuple[1], alias_base | dva);
    fdt64_st(&tuple[3], size);
    return fdt_appendprop(dt, node, "iommu-addresses", tuple, sizeof(tuple));
}

/* The run of stream `sid_idx` that maps segment `seg`, or NULL */
static const struct dcp6_run *dcp6_run_of(int sid_idx, int seg)
{
    for (int i = 0; i < dcp6.sid[sid_idx].nruns; i++)
        if (dcp6.sid[sid_idx].runs[i].seg == seg)
            return &dcp6.sid[sid_idx].runs[i];
    return NULL;
}

static int dcp6_set_list(void *dt, const char *path, const fdt32_t *ph, int count,
                         const char *names, int names_len)
{
    int node = fdt_path_offset(dt, path);
    if (node < 0)
        return -1;
    if (count && fdt_setprop(dt, node, "memory-region", ph, count * sizeof(*ph)))
        return -1;
    node = fdt_path_offset(dt, path);
    if (count && (node < 0 || fdt_setprop(dt, node, "memory-region-names", names, names_len)))
        return -1;
    node = fdt_path_offset(dt, path);
    if (node < 0 || fdt_setprop_u32(dt, node, dcp6.soc->marker, 1))
        return -1;
    return 0;
}

/* Same-boot ADT clock cells. Refusal is local to the scratch handoff. */
static int dcp25_publish_clock(void *dt)
{
    int disp = adt_path_offset(adt, "/arm-io/disp0");
    int arm = adt_path_offset(adt, "/arm-io");
    u32 len = 0;
    const u32 *ids = disp < 0 ? NULL : adt_getprop(adt, disp, "clock-ids", &len);
    u32 clock_ids[2];
    if (!ids || len != sizeof(clock_ids))
        bail("25G83 display clock IDs are missing\n");
    memcpy(clock_ids, ids, sizeof(clock_ids));
    if (clock_ids[0] != 345 || clock_ids[1] != 416)
        bail("25G83 display clock IDs are invalid\n");
    const u32 *freq = arm < 0 ? NULL : adt_getprop(adt, arm, "clock-frequencies", &len);
    if (!freq || len % 4 || len / 4 <= 416 - 256 || !freq[345 - 256] || freq[416 - 256])
        bail("25G83 display clock values are unavailable\n");
    fdt32_t cells[] = {cpu_to_fdt32(1), cpu_to_fdt32(345), cpu_to_fdt32(416),
                       cpu_to_fdt32(freq[345 - 256]), cpu_to_fdt32(freq[416 - 256])};
    int chosen = fdt_path_offset(dt, "/chosen");
    return chosen < 0 ? -1
                      : fdt_setprop(dt, chosen, "apple,j613-25g83-display-clock-adt", cells,
                                    sizeof(cells));
}

/*
 * A display pipe's firmware clocks: the clock-ids of its ADT node (`engine`, named `what` in the
 * log) index /arm-io clock-frequencies from DCP_CLOCK_ID_BASE.
 */
static int dcp6_read_clocks(int engine, const char *what, struct dcp6_clocks *c)
{
    int arm = adt_path_offset(adt, "/arm-io");
    u32 len = 0, flen = 0;
    const u8 *raw_ids = engine < 0 ? NULL : adt_getprop(adt, engine, "clock-ids", &len);
    const u8 *freq = arm < 0 ? NULL : adt_getprop(adt, arm, "clock-frequencies", &flen);
    u32 nclk = raw_ids ? len / sizeof(u32) : 0;
    memset(c, 0, sizeof(*c));
    if (!nclk || len % sizeof(u32) || nclk > DCP6_CLOCKS_MAX || !freq || flen % sizeof(u32))
        bail("%s clock metadata is missing or invalid\n", what);
    for (u32 i = 0; i < nclk; i++) {
        u32 id, hz;
        memcpy(&id, raw_ids + i * sizeof(u32), sizeof(id));
        if (id < DCP_CLOCK_ID_BASE || id - DCP_CLOCK_ID_BASE >= flen / sizeof(u32))
            bail("%s clock %u is out of range\n", what, id);
        for (u32 j = 0; j < i; j++)
            if (c->id[j] == id)
                bail("%s clock %u is duplicated\n", what, id);
        memcpy(&hz, freq + (id - DCP_CLOCK_ID_BASE) * sizeof(u32), sizeof(hz));
        c->id[i] = id;
        c->hz[i] = hz;
    }
    if (!c->hz[0])
        bail("%s primary clock frequency is zero\n", what);
    c->n = nclk;
    return 0;
}

static bool dcp6_disp0_profile_ok(void)
{
    u32 len = 0;
    int nub = adt_path_offset(adt, DCP6_NUB);
    const char *uuid = nub < 0 ? NULL : adt_getprop(adt, nub, "uuid", &len);
    if (dcp6.fw->uuid &&
        (!uuid || len != strlen(dcp6.fw->uuid) + 1 || memcmp(uuid, dcp6.fw->uuid, len))) {
        dlog("%s DCP image mismatch: nothing done\n", dcp6.fw->os_fw_name);
        return false;
    }
    char what[32];
    snprintf(what, sizeof(what), "%s display", dcp6.fw->os_fw_name);
    return dcp6_read_clocks(adt_path_offset(adt, "/arm-io/disp0"), what, &dcp6.clk) == 0;
}

/*
 * One fixed-clock provider /clock-<owner>-firmware-<id> per clock, and clocks, clock-names
 * (firmware-0, firmware-1, ...) and apple,clock-ids on the processor at `dcp_path`.
 */
static int dcp6_publish_clocks(void *dt, const char *dcp_path, const char *owner,
                               const struct dcp6_clocks *c)
{
    fdt32_t clocks[DCP6_CLOCKS_MAX], fw_ids[DCP6_CLOCKS_MAX];
    char names[DCP6_CLOCKS_MAX * 12];
    int names_len = 0;

    if (!c->n)
        return -1;
    for (u32 i = 0; i < c->n; i++) {
        char name[DCP6_NAME_LEN + 24], path[DCP6_NAME_LEN + 25];
        snprintf(name, sizeof(name), "clock-%s-firmware-%u", owner, c->id[i]);
        snprintf(path, sizeof(path), "/%s", name);
        int node = fdt_add_subnode(dt, 0, name);
        if (node < 0 || fdt_setprop_string(dt, node, "compatible", "fixed-clock") ||
            fdt_setprop_u32(dt, fdt_path_offset(dt, path), "#clock-cells", 0) ||
            fdt_setprop_u32(dt, fdt_path_offset(dt, path), "clock-frequency", c->hz[i]))
            return -1;
        u32 ph = dcp6_phandle(dt, path);
        if (!ph)
            return -1;
        clocks[i] = cpu_to_fdt32(ph);
        fw_ids[i] = cpu_to_fdt32(c->id[i]);
        names_len += snprintf(names + names_len, sizeof(names) - names_len, "firmware-%u", i) + 1;
    }
    if (fdt_setprop(dt, fdt_path_offset(dt, dcp_path), "clocks", clocks, c->n * sizeof(*clocks)) ||
        fdt_setprop(dt, fdt_path_offset(dt, dcp_path), "clock-names", names, names_len) ||
        fdt_setprop(dt, fdt_path_offset(dt, dcp_path), "apple,clock-ids", fw_ids,
                    c->n * sizeof(*fw_ids)))
        return -1;
    return 0;
}

/* Write the whole handoff into `dt` (a scratch copy). Any failure leaves it half-written. */
static int dcp6_publish(void *dt, const struct dcp6_dt *n)
{
    if (dcp6.soc->fw25 && dcp25_publish_clock(dt))
        return -1;
    u32 ph_dcp = dcp6_phandle(dt, n->dcp);
    u32 ph_disp = dcp6_phandle(dt, n->display);
    u32 ph_pio = dcp6_phandle(dt, n->piodma);
    if (!ph_dcp || !ph_disp || !ph_pio)
        return -1;

    fdt32_t mr[3][DCP6_SEGS_MAX];
    char names[3][DCP6_SEGS_MAX * DCP6_DEF_LEN];
    int count[3] = {0}, names_len[3] = {0};
    /* dcp's stream is in dart-dcp, display's and piodma's in dart-disp0 */
    const u64 alias_base[3] = {dcp6_alias(VM_DCP, 0), dcp6_alias(VM_DISP, 0),
                               dcp6_alias(VM_DISP, 0)};

    for (int i = 0; i < dcp6.nsegs; i++) {
        const struct dcp6_seg_def *d = &dcp6.derived[i];
        const struct dcp6_seg *s = &dcp6.segs[i];
        char name[DCP6_NAME_LEN];
        u32 ph;

        snprintf(name, sizeof(name), "%s@%lx", d->node, s->phys);
        if (i == dcp6.seg_oslog) {
            /* Added by the always-on part of this kboot */
            int resv = fdt_path_offset(dt, "/reserved-memory");
            int node = resv < 0 ? resv : fdt_subnode_offset(dt, resv, name);
            ph = node < 0 ? 0 : fdt_get_phandle(dt, node);
        } else {
            ph = dcp6_add_resv(dt, name, s->phys, s->size, d->compat);
        }
        if (!ph)
            return -1;

        int resv = fdt_path_offset(dt, "/reserved-memory");
        int node = resv < 0 ? resv : fdt_subnode_offset(dt, resv, name);
        if (node < 0)
            return -1;

        const struct dcp6_run *r;
        const u32 owner_ph[3] = {ph_dcp, ph_disp, ph_pio};
        fdt32_t iommu_tuples[3 * 5];
        int ntuples = 0;
        for (int k = 0; k < 3; k++) {
            if (k == 0 && i == dcp6.seg_oslog)
                r = NULL; /* physical buffer: memory-region entry only, no DART address */
            else if (!(r = dcp6_run_of(k, i)))
                continue;
            if (r) {
                fdt32_t *tuple = &iommu_tuples[ntuples * 5];
                tuple[0] = cpu_to_fdt32(owner_ph[k]);
                fdt64_st(&tuple[1], alias_base[k] | r->dva);
                fdt64_st(&tuple[3], r->size);
                ntuples++;
            }
            size_t nl = strlen(d->name) + 1;
            mr[k][count[k]++] = cpu_to_fdt32(ph);
            memcpy(names[k] + names_len[k], d->name, nl);
            names_len[k] += nl;
        }
        if (ntuples && fdt_appendprop(dt, node, "iommu-addresses", iommu_tuples,
                                      ntuples * 5 * sizeof(fdt32_t)))
            return -1;
    }

    if (dcp6_set_list(dt, n->dcp, mr[0], count[0], names[0], names_len[0]) ||
        dcp6_set_list(dt, n->display, mr[1], count[1], names[1], names_len[1]) ||
        dcp6_set_list(dt, n->piodma, mr[2], count[2], names[2], names_len[2]))
        return -1;

    int dcp = fdt_path_offset(dt, n->dcp);
    if (dcp < 0 || fdt_setprop_string(dt, dcp, "apple,firmware-uuid", dcp6.uuid))
        return -1;
    dcp = fdt_path_offset(dt, n->dcp);
    if (dcp < 0 || firmware_set_fdt(dt, dcp, "apple,firmware-version", dcp6_fw_release()))
        return -1;
    dcp = fdt_path_offset(dt, n->dcp);
    if (dcp < 0 || firmware_set_fdt(dt, dcp, "apple,firmware-compat", dcp6_fw_release()))
        return -1;
    if (dcp6.fw && dcp6.fw->disp0_clocks && dcp6_publish_clocks(dt, n->dcp, "dcp", &dcp6.clk))
        return -1;
    u32 nits = dcp6_adt_max_nits();
    if (nits) {
        dcp = fdt_path_offset(dt, n->dcp);
        if (dcp < 0)
            return -1;
        int panel = fdt_subnode_offset(dt, dcp, "panel");
        if (panel >= 0 && !fdt_getprop(dt, panel, "apple,max-brightness", NULL) &&
            fdt_setprop_u32(dt, panel, "apple,max-brightness", nits))
            return -1;
    }
    return 0;
}

static bool dcp6_optout(void *dt, const char *name)
{
    int chosen = fdt_path_offset(dt, "/chosen");
    int len = 0;
    const char *val = chosen >= 0 ? fdt_getprop(dt, chosen, name, &len) : NULL;
    return val && (len != 2 || strcmp(val, "1"));
}

static bool dcp6_armed(void *dt)
{
    if (!dcp6.soc->optin)
        return true;
    int chosen = fdt_path_offset(dt, "/chosen");
    int len = 0;
    const char *optin = chosen >= 0 ? fdt_getprop(dt, chosen, dcp6.soc->optin, &len) : NULL;
    if (optin)
        return !kboot_config_lost() && len == 2 && !strcmp(optin, "1");
    if (dcp6.fw && dcp6.fw->os_fw == V27_2)
        return !kboot_config_lost() && !dcp6_optout(dt, "aurora,m3-defaults");
    return false;
}

/* The segments' reservations: __OS_LOG's is in place, the others do not collide with anything */
static int dcp6_check_resv(void *dt)
{
    for (int i = 0; i < dcp6.nsegs; i++) {
        const struct dcp6_seg *s = &dcp6.segs[i];
        char name[DCP6_NAME_LEN];

        snprintf(name, sizeof(name), "%s@%lx", dcp6.derived[i].node, s->phys);
        int node = dcp6_find_resv(dt, name, s->phys, s->size);
        if (i == dcp6.seg_oslog) {
            if (node < 0 || !fdt_get_phandle(dt, node) ||
                !fdt_getprop(dt, node, DCP6_OSLOG_PROP, NULL))
                bail("dcp __OS_LOG is not reserved as /reserved-memory/%s\n", name);
        } else if (node != -FDT_ERR_NOTFOUND) {
            bail("/reserved-memory/%s already exists\n", name);
        } else if (dcp6_resv_conflict(dt, s->phys, s->size, "dcp segment")) {
            return -1;
        }
    }
    return 0;
}

static bool t6041_headless(void *dt);

static __attribute__((noinline)) void dcp6_handoff(void *dt)
{
    struct dcp6_dt n;

    int dcp = fdt_path_offset(dt, "dcp");
    if (dcp >= 0 && fdt_getprop(dt, dcp, dcp6.soc->marker, NULL)) {
        dlog("handoff already published\n");
        return;
    }
    if (dcp6_check_adt() || dcp6_check_dt(dt, &n) || dcp6_check_resv(dt)) {
        dlog("armed, but handoff NOT published; display nodes untouched\n");
        return;
    }

    void *scratch = dcp6_scratch(dt);
    if (!scratch)
        return;
    if (dcp6_publish(scratch, &n)) {
        dlog("DT write failed (full?); handoff NOT published, nothing changed\n");
        free(scratch);
        return;
    }
    /* Every check passed and the device tree is ready: now the lock, if it is still due */
    if (dcp6.lock_due && !dcp6_lock_now()) {
        dlog("armed, but handoff NOT published; display nodes untouched\n");
        free(scratch);
        return;
    }
    if (dcp6_commit(dt, scratch))
        return;
    dlog("handoff published (firmware %s, %s); display nodes left disabled, marker %s set\n",
         dcp6.uuid, os_firmware.string, dcp6.soc->marker);
}

/*
 * T6030 external display processors (dcpext0, dcpext1), independent of the running panel
 * transaction. The memory handoff only describes the preloaded firmware memory; it does not
 * access the external ASC or its DART. The display DART handoff only reads that DART's state, and
 * only while the processor's CPU power domain is on; it never restarts or locks it. Every external
 * node stays disabled until a kernel that knows the markers enables it.
 *
 * Both processors are armed by the same /chosen flags: aurora,t6030-dcpext for memory only and
 * aurora,t6030-dispext for the display DART and its prerequisite memory. dcpext1 is handed off
 * only if the ADT has it and the device tree describes it (alias dcpext1); otherwise it is
 * skipped and nothing changes. Each
 * handoff is its own transaction, so a refused dcpext1 leaves dcpext0's in place.
 *
 * T6034 (M3 Max 14-core: J514M, J516M): the same handoff for dcpext0 and dcpext1 at the T6034
 * addresses, armed by aurora,t6034-dcpext / aurora,t6034-dispext (see dcpext6_socs[]). Each ADT
 * nub has the T6030 four-segment layout and shares the panel's __TEXT. The marker and scanout
 * names stay the T6030 ones: they name the handoff protocol the kernel checks, not the SoC.
 */
#define DCPEXT6_MARKER  "apple,t6030-dcpext-memory-ready"
#define DCPEXT6_SEGS    4
#define DISPEXT6_MARKER "apple,t6030-dispext-handoff"

struct dcpext6_inst {
    const char *name;     /* log name */
    const char *alias;    /* device tree alias of the processor */
    bool optional;        /* skipped if the ADT or the device tree does not have it */
    const char *adt_dcp;  /* ADT processor node */
    const char *adt_nub;  /* its iop nub */
    const char *adt_dart; /* ADT firmware DART (stream 5) */
    const char *adt_disp; /* ADT display DART (streams 0 and 4) */
    const char *adt_pipe; /* ADT display pipe: display windows and clock IDs */
    const char *resv;     /* /reserved-memory name prefix of the data and heap segments */
    u64 coproc, dart;     /* processor and firmware DART registers */
    const char *dcp_path; /* device tree path of the processor */
    /* Display DART, added as dart_path, with scanout_path as the processor's scanout child */
    const char *disp; /* /reserved-memory name prefix of its page tables */
    u64 disp_dart, disp_reg1;
    u32 disp_irq;
    const char *dart_name, *dart_path, *scanout_path;
    /* The processor's CPU power state: PMGR offset, device tree node and label */
    u32 ps_reg;
    const char *ps_path, *ps_label;
    const char *log; /* prefix of the display DART messages */
};

static const struct dcpext6_inst dcpext6_insts[] = {
    {
        .name = "dcpext",
        .alias = "dcpext0",
        .adt_dcp = "/arm-io/dcpext0",
        .adt_nub = "/arm-io/dcpext0/iop-dcpext0-nub",
        .adt_dart = "/arm-io/dart-dcpext0",
        .adt_disp = "/arm-io/dart-dispext0",
        .adt_pipe = "/arm-io/dispext0",
        .resv = "dcpext0",
        .coproc = 0x2d2c00000UL,
        .dart = 0x2d130c000UL,
        .dcp_path = "/soc/dcp@2d2c00000",
        .disp = "dispext0",
        .disp_dart = 0x2d1304000UL,
        .disp_reg1 = 0x2d1300000UL,
        .disp_irq = 651,
        .dart_name = "iommu@2d1304000",
        .dart_path = "/soc/iommu@2d1304000",
        .scanout_path = "/soc/dcp@2d2c00000/scanout",
        .ps_reg = 0x3e0,
        .ps_path = "/soc/power-management@350700000/power-controller@3e0",
        .ps_label = "dispext0_cpu",
        .log = "",
    },
    {
        /* Registers 0x4000000 above dcpext0's; display DART interrupt as its firmware DART's */
        .name = "dcpext1",
        .alias = "dcpext1",
        .optional = true,
        .adt_dcp = "/arm-io/dcpext1",
        .adt_nub = "/arm-io/dcpext1/iop-dcpext1-nub",
        .adt_dart = "/arm-io/dart-dcpext1",
        .adt_disp = "/arm-io/dart-dispext1",
        .adt_pipe = "/arm-io/dispext1",
        .resv = "dcpext1",
        .coproc = 0x2d6c00000UL,
        .dart = 0x2d530c000UL,
        .dcp_path = "/soc/dcp@2d6c00000",
        .disp = "dispext1",
        .disp_dart = 0x2d5304000UL,
        .disp_reg1 = 0x2d5300000UL,
        .disp_irq = 689,
        .dart_name = "iommu@2d5304000",
        .dart_path = "/soc/iommu@2d5304000",
        .scanout_path = "/soc/dcp@2d6c00000/scanout",
        .ps_reg = 0x3f8,
        .ps_path = "/soc/power-management@350700000/power-controller@3f8",
        .ps_label = "dispext1_cpu",
        .log = "dispext1: ",
    },
};

/*
 * T6034 (J514M/J516M) external display processors from the ADT (arm-io ranges applied): dcpext0
 * sits 0x8000_0000 below the panel's DCP and dcpext1 sits at 0x4_4ac0_0000. Each dart-dispextN
 * shares its interrupt with dart-dcpextN, as on T6030. DISPEXTn-CPU-V is a virtual ADT gate; the
 * real CPU power state is DISPEXTn_CPU in the second PMGR (0x2_9280_0000).
 */
static const struct dcpext6_inst dcpext6_insts_t6034[] = {
    {
        .name = "dcpext",
        .alias = "dcpext0",
        .adt_dcp = "/arm-io/dcpext0",
        .adt_nub = "/arm-io/dcpext0/iop-dcpext0-nub",
        .adt_dart = "/arm-io/dart-dcpext0",
        .adt_disp = "/arm-io/dart-dispext0",
        .adt_pipe = "/arm-io/dispext0",
        .resv = "dcpext0",
        .coproc = 0x306c00000UL,
        .dart = 0x30530c000UL,
        .dcp_path = "/soc/dcp@306c00000",
        .disp = "dispext0",
        .disp_dart = 0x305304000UL,
        .disp_reg1 = 0x305300000UL,
        .disp_irq = 1047,
        .dart_name = "iommu@305304000",
        .dart_path = "/soc/iommu@305304000",
        .scanout_path = "/soc/dcp@306c00000/scanout",
        .ps_reg = 0x4a8,
        .ps_path = "/soc/power-management@292800000/power-controller@4a8",
        .ps_label = "dispext0_cpu",
        .log = "",
    },
    {
        .name = "dcpext1",
        .alias = "dcpext1",
        .optional = true,
        .adt_dcp = "/arm-io/dcpext1",
        .adt_nub = "/arm-io/dcpext1/iop-dcpext1-nub",
        .adt_dart = "/arm-io/dart-dcpext1",
        .adt_disp = "/arm-io/dart-dispext1",
        .adt_pipe = "/arm-io/dispext1",
        .resv = "dcpext1",
        .coproc = 0x44ac00000UL,
        .dart = 0x44930c000UL,
        .dcp_path = "/soc/dcp@44ac00000",
        .disp = "dispext1",
        .disp_dart = 0x449304000UL,
        .disp_reg1 = 0x449300000UL,
        .disp_irq = 1083,
        .dart_name = "iommu@449304000",
        .dart_path = "/soc/iommu@449304000",
        .scanout_path = "/soc/dcp@44ac00000/scanout",
        .ps_reg = 0x4f8,
        .ps_path = "/soc/power-management@292800000/power-controller@4f8",
        .ps_label = "dispext1_cpu",
        .log = "dispext1: ",
    },
};

/* What differs between the SoCs whose external processors are handed off */
struct dcpext6_soc {
    u32 chip;
    const char *mem_flag, *disp_flag; /* /chosen flags arming the handoffs */
    u64 pmgr;                         /* PMGR base of the dispextN_cpu power states */
    const char *pwrstate_compat;
    const char *dart_compat; /* the display DART's first compatible, before apple,t8110-dart */
    u32 aic_cells;           /* #interrupt-cells of the AIC */
    const struct dcpext6_inst *insts;
    size_t ninsts;
};

static const struct dcpext6_soc dcpext6_socs[] = {
    {
        .chip = T6030,
        .mem_flag = "aurora,t6030-dcpext",
        .disp_flag = "aurora,t6030-dispext",
        .pmgr = 0x350700000UL,
        .pwrstate_compat = "apple,t6030-pmgr-pwrstate",
        .dart_compat = "apple,t6030-dart",
        .aic_cells = 3,
        .insts = dcpext6_insts,
        .ninsts = ARRAY_SIZE(dcpext6_insts),
    },
    {
        .chip = T6034,
        .mem_flag = "aurora,t6034-dcpext",
        .disp_flag = "aurora,t6034-dispext",
        .pmgr = 0x292800000UL,
        .pwrstate_compat = "apple,t6031-pmgr-pwrstate",
        .dart_compat = "apple,t6031-dart",
        .aic_cells = 4,
        .insts = dcpext6_insts_t6034,
        .ninsts = ARRAY_SIZE(dcpext6_insts_t6034),
    },
};

/* This boot's entry of dcpext6_socs[], set by dcpext6_handoffs() */
static const struct dcpext6_soc *dcpext6;

#define DCPEXT6_DISP_WINDOWS 6

/* The ADT display pipe supplies disp-0..5. Keep the coprocessor window from the kernel DT. */
static int dcpext6_read_windows(const struct dcpext6_inst *inst, fdt64_t *reg)
{
    int trace[8];
    if (adt_path_offset_trace(adt, inst->adt_pipe, trace) < 0)
        bail("%s display pipe missing from ADT\n", inst->name);
    for (int i = 0; i < DCPEXT6_DISP_WINDOWS; i++) {
        u64 addr, size;
        if (adt_get_reg(adt, trace, "reg", i, &addr, &size) || !addr || !size ||
            (addr & (SZ_16K - 1)) || addr + size < addr)
            bail("%s display window %d is missing or invalid\n", inst->name, i);
        reg[2 * i] = cpu_to_fdt64(addr);
        reg[2 * i + 1] = cpu_to_fdt64(size);
    }
    return 0;
}

static int dcpext6_publish(void *dt, const struct dcpext6_inst *inst)
{
    const char *alias = inst->alias;
    const u32 flags[DCPEXT6_SEGS] = {SEG_FLAGS_TEXT, SEG_FLAGS_DATA, SEG_FLAGS_OSLOG,
                                     SEG_FLAGS_HEAP};
    char path[96];
    int node = dcp6_alias_path(dt, alias, path, sizeof(path));
    if (node < 0 || dcp6_status_disabled(dt, node, alias) || dcp6_cells_2_2(dt, node, alias))
        return -1;
    int panel = fdt_path_offset(dt, "dcp");
    int len;
    const fdt32_t *ready = panel < 0 ? NULL : fdt_getprop(dt, panel, dcp6.soc->marker, &len);
    if (!dcp6.fw || !dcp6.uuid[0] || !ready || len != sizeof(*ready) || fdt32_ld(ready) != 1)
        bail("%s needs the validated panel handoff first\n", inst->name);
    if (!dcpext6 || chip_id != dcpext6->chip)
        return -1;
    if (fdt_getprop(dt, node, "memory-region", NULL) || fdt_getprop(dt, node, DCPEXT6_MARKER, NULL))
        bail("%s already has memory metadata\n", inst->name);

    u64 base;
    if (dcp6_adt_reg(inst->adt_dart, 0, &base) || base != inst->dart ||
        dcp6_check_iommu(dt, node, alias, DCP6_SID_DCP, base, DCP6_DART_VM_BASE,
                         DCP6_DART_VM_SIZE) < 0)
        return -1;
    const fdt64_t *reg = fdt_getprop(dt, node, "reg", &len);
    if (dcp6_adt_reg(inst->adt_dcp, 0, &base) || base != inst->coproc || !reg || len < 16 ||
        fdt64_ld(reg) != base)
        bail("%s ASC address mismatch\n", inst->name);

    int nub = adt_path_offset(adt, inst->adt_nub);
    if (nub < 0)
        return -1;
    u32 seglen = 0, nameslen = 0, uuidlen = 0, loaded;
    const struct adt_segment_ranges *ranges = adt_getprop(adt, nub, "segment-ranges", &seglen);
    const char *names = adt_getprop(adt, nub, "segment-names", &nameslen);
    const char *uuid = adt_getprop(adt, nub, "uuid", &uuidlen);
    /* The external processor shares the validated panel image and its text reservation. */
    if (!ranges || seglen != DCPEXT6_SEGS * sizeof(*ranges) || !names || !uuid ||
        uuidlen != strlen(dcp6.uuid) + 1 || memcmp(uuid, dcp6.uuid, uuidlen) ||
        dcp6_adt_u32(nub, "pre-loaded", &loaded) || loaded != 1)
        bail("%s firmware metadata invalid\n", inst->name);
    if (!dcp6_seg_name_is(names, nameslen, 1, "__DATA") ||
        !dcp6_seg_name_is(names, nameslen, 2, "__OS_LOG"))
        return -1;

    struct dcp6_seg segs[DCPEXT6_SEGS];
    u64 dram_base, dram_size;
    if (dcp6_dram(&dram_base, &dram_size))
        return -1;
    for (int i = 0; i < DCPEXT6_SEGS; i++) {
        struct adt_segment_ranges r;
        memcpy(&r, &ranges[i], sizeof(r));
        struct dcp6_seg *s = &segs[i];
        *s = (struct dcp6_seg){r.phys, ALIGN_UP((u64)r.size, SZ_16K), r.remap, r.unk};
        if (s->flags != flags[i] || !r.size || s->size > DCP6_SEG_MAX_SIZE ||
            (s->phys & (SZ_16K - 1)) || s->phys < dram_base || s->phys + s->size < s->phys ||
            s->phys + s->size > dram_base + dram_size)
            return -1;
        if (i == SEG_OSLOG) {
            if (s->remap != s->phys || s->size > DCP6_OSLOG_MAX)
                return -1;
        } else {
            if (s->remap < DCP6_DART_VM_BASE || (s->remap & (SZ_16K - 1)) ||
                s->remap - DCP6_DART_VM_BASE + s->size > DCP6_DART_VM_SIZE)
                return -1;
            /* Firmware is already excluded from the usable RAM window. */
            u64 ram_end = kboot_ram_base() + kboot_ram_size();
            if (!(s->phys + s->size <= kboot_ram_base() || s->phys >= ram_end) ||
                dcp6_carveout_conflict(s->phys, s->size, alias))
                return -1;
        }
        for (int j = 0; j < i; j++) {
            if (dcp6_overlaps(s->phys, s->size, segs[j].phys, segs[j].size) ||
                (i != SEG_OSLOG && j != SEG_OSLOG &&
                 dcp6_overlaps(s->remap, s->size, segs[j].remap, segs[j].size)))
                return -1;
        }
    }
    /* Only the immutable text may alias the panel's firmware allocation. */
    if (dcp6.seg_text < 0 || dcp6.seg_text >= dcp6.nsegs ||
        segs[0].phys != dcp6.segs[dcp6.seg_text].phys ||
        segs[0].size != dcp6.segs[dcp6.seg_text].size ||
        segs[0].remap != dcp6.segs[dcp6.seg_text].remap)
        return -1;

    fdt64_t disp_reg[2 * (1 + DCPEXT6_DISP_WINDOWS)];
    struct dcp6_clocks clk;
    if (dcp6.fw->dispext_resources) {
        /* FDT properties are only 4-byte aligned. */
        memcpy(disp_reg, (const u8 *)reg, 2 * sizeof(*reg));
        if (!fdt64_ld(disp_reg + 1) || dcpext6_read_windows(inst, disp_reg + 2) ||
            dcp6_read_clocks(adt_path_offset(adt, inst->adt_pipe), alias, &clk))
            return -1;
    }

    u32 owner = dcp6_phandle(dt, path);
    if (!owner)
        return -1;
    fdt32_t mr[DCPEXT6_SEGS];
    for (int i = 0; i < DCPEXT6_SEGS; i++) {
        struct dcp6_seg *s = &segs[i];
        char name[64];
        if (i == SEG_TEXT || i == SEG_OSLOG) {
            snprintf(name, sizeof(name), "%s@%lx", i == SEG_TEXT ? "dcp-text" : DCP6_OSLOG_NODE,
                     s->phys);
            node = dcp6_find_resv(dt, name, s->phys, s->size);
            if (node < 0 ||
                (i == SEG_TEXT && fdt_node_check_compatible(dt, node, "apple,asc-mem")) ||
                (i == SEG_OSLOG && (!fdt_getprop(dt, node, DCP6_OSLOG_PROP, NULL) ||
                                    fdt_getprop(dt, node, "iommu-addresses", NULL))))
                return -1;
            mr[i] = cpu_to_fdt32(fdt_get_phandle(dt, node));
        } else {
            if (dcp6_resv_conflict(dt, s->phys, s->size, alias))
                return -1;
            snprintf(name, sizeof(name), "%s-%s@%lx", inst->resv, i == SEG_DATA ? "data" : "heap",
                     s->phys);
            mr[i] = cpu_to_fdt32(dcp6_add_resv(dt, name, s->phys, s->size, "apple,asc-mem"));
            node = fdt_node_offset_by_phandle(dt, fdt32_to_cpu(mr[i]));
        }
        if (!mr[i] || node < 0)
            return -1;
        if (i != SEG_OSLOG && dcp6_append_iommu_addr(dt, node, owner, DCP6_DART_VM_BASE,
                                                     s->remap - DCP6_DART_VM_BASE, s->size))
            return -1;
    }
    if (dcp6.fw->dispext_resources) {
        static const char names[] = "coproc\0disp-0\0disp-1\0disp-2\0disp-3\0disp-4\0disp-5";
        node = fdt_path_offset(dt, path);
        if (node < 0 || fdt_setprop(dt, node, "reg", disp_reg, sizeof(disp_reg)) ||
            fdt_setprop(dt, node, "reg-names", names, sizeof(names)) ||
            dcp6_publish_clocks(dt, path, alias, &clk))
            return -1;
    }

    static const char mr_names[] = "asc-firmware\0dcp_data\0os_log\0heap";
    node = fdt_path_offset(dt, path);
    if (node < 0 || fdt_setprop(dt, node, "memory-region", mr, sizeof(mr)) ||
        fdt_setprop(dt, node, "memory-region-names", mr_names, sizeof(mr_names)) ||
        fdt_setprop_string(dt, node, "apple,firmware-uuid", dcp6.uuid) ||
        firmware_set_fdt(dt, node, "apple,firmware-version", dcp6_fw_release()) ||
        firmware_set_fdt(dt, node, "apple,firmware-compat", dcp6_fw_release()) ||
        fdt_setprop_u32(dt, node, DCPEXT6_MARKER, 1))
        return -1;
    return 0;
}

static void dcpext6_handoff(void *dt, const struct dcpext6_inst *inst)
{
    void *scratch = dcp6_scratch(dt);
    if (!scratch)
        return;
    if (dcpext6_publish(scratch, inst)) {
        dlog("%s memory handoff rejected; panel handoff unchanged\n", inst->name);
        free(scratch);
        return;
    }
    if (!dcp6_commit(dt, scratch))
        dlog("%s memory handoff published; CPU untouched, node disabled\n", inst->name);
}

struct dispext6_tables {
    u64 lo[2], hi[2];
    u32 tcr[2], ttbr[2];
};

/* Read only, including on refusal. Never restart or lock the display DART. */
static int dispext6_check_inner(const struct dcpext6_inst *inst, struct dispext6_tables *t)
{
    const u32 sid[2] = {0, 4};
    /* Do not access the external display aperture unless its CPU domain is on. */
    if ((read32(dcpext6->pmgr + inst->ps_reg) & 0xf0) != 0xf0)
        return -1;
    if (!(read32(inst->disp_dart + DART_T8110_PROTECT) & DART_T8110_PROTECT_TTBR_TCR))
        return -1;
    for (int i = 0; i < 2; i++) {
        t->tcr[i] = read32(inst->disp_dart + DART_T8110_TCR(sid[i]));
        t->ttbr[i] = read32(inst->disp_dart + DART_T8110_TTBR(sid[i]));
        if (!(t->tcr[i] & DART_T8110_TCR_TRANSLATE) ||
            (t->tcr[i] & (DART_T8110_TCR_BYPASS_DART | DART_T8110_TCR_FOUR_LEVEL)) ||
            !(t->ttbr[i] & DART_T8110_TTBR_VALID))
            return -1;
        u64 root = (u64)FIELD_GET(DART_T8110_TTBR_ADDR, t->ttbr[i]) << DART_T8110_TTBR_SHIFT;
        if (root < t->lo[i] || root + DART_PAGE > t->hi[i])
            return -1;
        /* Refuse even invalid-but-nonzero entries: ownership must be unambiguous. */
        for (u32 n = 0; n < DART_ENTRIES; n++)
            if (read64(root + 8 * n))
                return -1;
    }
    return 0;
}

static int dispext6_publish(void *dt, const struct dcpext6_inst *inst)
{
    struct dispext6_tables t;
    const char *adt_path = inst->adt_disp;
    const char *pt_names[2] = {"pt-region-0", "pt-region-4"};
    const char *ext_path = inst->dcp_path;
    u64 base, vm_base, vm_size, dram_base, dram_size;
    u32 irq;
    int a = adt_path_offset(adt, adt_path);
    int ext = fdt_path_offset(dt, ext_path), len;
    const fdt32_t *ready = ext < 0 ? NULL : fdt_getprop(dt, ext, DCPEXT6_MARKER, &len);
    if (!dcpext6 || chip_id != dcpext6->chip || a < 0 || ext < 0 || !ready || len != 4 ||
        fdt32_ld(ready) != 1 || dcp6_status_disabled(dt, ext, inst->alias) ||
        fdt_path_offset(dt, inst->dart_path) != -FDT_ERR_NOTFOUND ||
        fdt_path_offset(dt, inst->scanout_path) != -FDT_ERR_NOTFOUND)
        return -1;
    if (dcp6_adt_reg(adt_path, 0, &base) || base != inst->disp_dart ||
        dcp6_adt_reg(adt_path, 1, &base) || base != inst->disp_reg1 ||
        dcp6_adt_u32(a, "interrupts", &irq) || irq != inst->disp_irq ||
        dcp6_adt_u64(a, "vm-base", &vm_base) || vm_base != DCP6_DART_VM_BASE ||
        dcp6_adt_u64(a, "vm-size", &vm_size) || vm_size != DCP6_DART_VM_SIZE ||
        dcp6_dram(&dram_base, &dram_size))
        return -1;
    for (int i = 0; i < 2; i++) {
        if (dcp6_adt_u64_pair(a, pt_names[i], &t.lo[i], &t.hi[i]) || t.hi[i] <= t.lo[i] ||
            t.hi[i] - t.lo[i] > DART_PT_MAX_SIZE || ((t.lo[i] | t.hi[i]) & (DART_PAGE - 1)) ||
            t.lo[i] < dram_base || t.hi[i] > dram_base + dram_size ||
            dcp6_overlaps(t.lo[i], t.hi[i] - t.lo[i], kboot_ram_base(), kboot_ram_size()) ||
            dcp6_carveout_conflict(t.lo[i], t.hi[i] - t.lo[i], pt_names[i]) ||
            dcp6_resv_conflict(dt, t.lo[i], t.hi[i] - t.lo[i], pt_names[i]))
            return -1;
    }
    if (dcp6_overlaps(t.lo[0], t.hi[0] - t.lo[0], t.lo[1], t.hi[1] - t.lo[1]))
        return -1;

    int fw = dcp6_check_iommu(dt, ext, inst->alias, DCP6_SID_DCP, inst->dart, DCP6_DART_VM_BASE,
                              DCP6_DART_VM_SIZE);
    if (fw < 0)
        return -1;
    /* Copy only validated local interrupt-controller and power-domain references. */
    const fdt32_t *prop = fdt_getprop(dt, fw, "interrupt-parent", &len);
    if (!prop || len != 4)
        return -1;
    u32 aic = fdt32_ld(prop);
    int parent = fdt_node_offset_by_phandle(dt, aic);
    if (parent < 0 || !fdt_getprop(dt, parent, "interrupt-controller", NULL))
        return -1;
    prop = fdt_getprop(dt, parent, "#interrupt-cells", &len);
    if (!prop || len != 4 || fdt32_ld(prop) != dcpext6->aic_cells)
        return -1;
    prop = fdt_getprop(dt, fw, "power-domains", &len);
    if (!prop || len != 4)
        return -1;
    u32 pd = fdt32_ld(prop);
    parent = fdt_node_offset_by_phandle(dt, pd);
    const char *label = parent < 0 ? NULL : fdt_getprop(dt, parent, "label", &len);
    if (!label || len < 0 || (size_t)len != strlen(inst->ps_label) + 1 ||
        memcmp(label, inst->ps_label, len))
        return -1;
    if (parent != fdt_path_offset(dt, inst->ps_path) ||
        fdt_node_check_compatible(dt, parent, dcpext6->pwrstate_compat))
        return -1;
    prop = fdt_getprop(dt, parent, "#power-domain-cells", &len);
    if (!prop || len != 4 || fdt32_ld(prop))
        return -1;
    prop = fdt_getprop(dt, parent, "reg", &len);
    if (!prop || len != 8 || fdt32_ld(prop) != inst->ps_reg || fdt32_ld(prop + 1) != 4)
        return -1;

    int guard = dcp6_guard_begin();
    int ret = dispext6_check_inner(inst, &t);
    if (dcp6_guard_end(guard) || ret)
        return -1;

    fdt32_t mr[2], state[6];
    for (int i = 0; i < 2; i++) {
        char name[80];
        snprintf(name, sizeof(name), "%s-pt%d@%lx", inst->disp, i ? 4 : 0, t.lo[i]);
        u32 ph = dcp6_add_resv(dt, name, t.lo[i], t.hi[i] - t.lo[i], NULL);
        if (!ph)
            return -1;
        mr[i] = cpu_to_fdt32(ph);
        state[3 * i] = cpu_to_fdt32(i ? 4 : 0);
        state[3 * i + 1] = cpu_to_fdt32(t.tcr[i]);
        state[3 * i + 2] = cpu_to_fdt32(t.ttbr[i]);
    }
    int soc = fdt_path_offset(dt, "/soc");
    int dart = fdt_add_subnode(dt, soc, inst->dart_name);
    char compat[48];
    size_t compat_len = strlen(dcpext6->dart_compat) + 1;
    memcpy(compat, dcpext6->dart_compat, compat_len);
    memcpy(compat + compat_len, "apple,t8110-dart", sizeof("apple,t8110-dart"));
    compat_len += sizeof("apple,t8110-dart");
    const char names[] = "sid0-page-tables\0sid4-page-tables";
    fdt64_t reg[] = {cpu_to_fdt64(inst->disp_dart), cpu_to_fdt64(0x4000)};
    fdt64_t range[] = {cpu_to_fdt64(vm_base), cpu_to_fdt64(vm_size)};
    /* AIC_IRQ, then the die (T6034's four cells), the number and IRQ_TYPE_LEVEL_HIGH */
    fdt32_t interrupts[4] = {cpu_to_fdt32(0), cpu_to_fdt32(0), cpu_to_fdt32(irq), cpu_to_fdt32(4)};
    size_t irq_cells = dcpext6->aic_cells;
    if (irq_cells == 3) {
        interrupts[1] = cpu_to_fdt32(irq);
        interrupts[2] = cpu_to_fdt32(4);
    }
    if (dart < 0 || fdt_setprop(dt, dart, "compatible", compat, compat_len) ||
        fdt_setprop_string(dt, dart, "status", "disabled") ||
        fdt_setprop_u32(dt, dart, "#iommu-cells", 1) ||
        fdt_setprop(dt, dart, "reg", reg, sizeof(reg)) ||
        fdt_setprop(dt, dart, "apple,dma-range", range, sizeof(range)) ||
        fdt_setprop_u32(dt, dart, "interrupt-parent", aic) ||
        fdt_setprop(dt, dart, "interrupts", interrupts, irq_cells * sizeof(*interrupts)) ||
        fdt_setprop_u32(dt, dart, "power-domains", pd) ||
        fdt_setprop(dt, dart, "memory-region", mr, sizeof(mr)) ||
        fdt_setprop(dt, dart, "memory-region-names", names, sizeof(names)) ||
        fdt_setprop(dt, dart, "apple,inherited-dart-state", state, sizeof(state)) ||
        fdt_setprop_u32(dt, dart, DISPEXT6_MARKER, 1))
        return -1;
    u32 ph = dcp6_phandle(dt, inst->dart_path);
    ext = fdt_path_offset(dt, ext_path);
    int scanout = fdt_add_subnode(dt, ext, "scanout");
    fdt32_t iommu[] = {cpu_to_fdt32(ph), cpu_to_fdt32(0)};
    if (!ph || scanout < 0 ||
        fdt_setprop_string(dt, scanout, "compatible", "apple,t6030-dispext-scanout") ||
        fdt_setprop_string(dt, scanout, "status", "disabled") ||
        fdt_setprop_u32(dt, scanout, "#address-cells", 2) ||
        fdt_setprop_u32(dt, scanout, "#size-cells", 2) ||
        fdt_setprop(dt, scanout, "iommus", iommu, sizeof(iommu)) ||
        fdt_setprop_u32(dt, scanout, DISPEXT6_MARKER, 1))
        return -1;
    return 0;
}

static void dispext6_handoff(void *dt, const struct dcpext6_inst *inst)
{
    void *scratch = dcp6_scratch(dt);
    if (!scratch)
        return;
    if (dispext6_publish(scratch, inst)) {
        dlog("%sdisplay DART handoff rejected; existing handoffs unchanged\n", inst->log);
        free(scratch);
        return;
    }
    if (!dcp6_commit(dt, scratch))
        dlog("%sempty external display DART handoff published; hardware untouched\n", inst->log);
}

/* A /chosen flag set to "1" (by the device tree or a boot.bin config line chosen.<name>=1) */
static bool dcpext6_flag(void *dt, const char *name)
{
    int chosen = fdt_path_offset(dt, "/chosen"), len = 0;
    const char *opt = chosen < 0 ? NULL : fdt_getprop(dt, chosen, name, &len);
    if (!opt && chosen >= 0 && !strncmp(name, "aurora,", 7)) {
        /* LEGACY-ASAHI(2027-02-28): a device tree built before the rename names the flag asahi,<x>
         */
        char legacy[64];
        size_t n = strlen(name + 7);
        if (n + 7 <= sizeof(legacy)) {
            memcpy(legacy, "asahi,", 6);
            memcpy(legacy + 6, name + 7, n + 1);
            opt = fdt_getprop(dt, chosen, legacy, &len);
        }
    }
    return opt && len == 2 && !memcmp(opt, "1", 2);
}

/* An optional processor is handed off only if both the ADT and the device tree have it */
static bool dcpext6_present(void *dt, const struct dcpext6_inst *inst)
{
    if (adt_path_offset(adt, inst->adt_dcp) < 0 || adt_path_offset(adt, inst->adt_nub) < 0) {
        dlog("%s: not in the ADT, no handoff\n", inst->name);
        return false;
    }
    if (!fdt_get_alias(dt, inst->alias)) {
        dlog("%s: the device tree does not describe it, no handoff\n", inst->name);
        return false;
    }
    return true;
}

/* dcpext0, dcpext1, ...; each processor's memory handoff before its display DART handoff */
static void dcpext6_handoffs(void *dt)
{
    dcpext6 = NULL;
    for (size_t i = 0; i < ARRAY_SIZE(dcpext6_socs) && !dcpext6; i++)
        if (dcpext6_socs[i].chip == dcp6.soc->chip)
            dcpext6 = &dcpext6_socs[i];
    if (!dcpext6 || chip_id != dcpext6->chip)
        return;

    bool disp = dcpext6_flag(dt, dcpext6->disp_flag);
    bool mem = disp || dcpext6_flag(dt, dcpext6->mem_flag);

    if (!mem && !disp)
        return;
    for (size_t i = 0; i < dcpext6->ninsts; i++) {
        const struct dcpext6_inst *inst = &dcpext6->insts[i];
        if (inst->optional && !dcpext6_present(dt, inst))
            continue;
        if (mem)
            dcpext6_handoff(dt, inst);
        if (disp)
            dispext6_handoff(dt, inst);
    }
}

/*
 * J616s external DCPs use the same four-segment ASC layout as the T6030
 * external DCPs. The kernel DT supplies disabled text/data/heap placeholders;
 * fill those only from this boot's ADT. In particular, do not enable the DCP,
 * its DART or any display route here: the kernel's PMP-aware gate owns that.
 */
struct t6041_ext {
    const char *name, *dt_path, *adt_path, *nub_path, *dart_path;
    u64 coproc, dart;
};

static const struct t6041_ext t6041_exts[] = {
    {"dcpext0", "/dcp@3a2e00000", "/arm-io/dcpext0", "/arm-io/dcpext0/iop-dcpext0-nub",
     "/arm-io/dart-dcpext0", 0x3a2e00000UL, 0x3a2340000UL},
    {"dcpext1", "/dcp@602e00000", "/arm-io/dcpext1", "/arm-io/dcpext1/iop-dcpext1-nub",
     "/arm-io/dart-dcpext1", 0x602e00000UL, 0x602340000UL},
    /*
     * J614s: no dcpext0 in the ADT; its HDMI processor is dcpext2. Only a
     * device tree that describes /dcp@606e00000 gets it (t6040-j614s.dts).
     */
    {"dcpext2", "/dcp@606e00000", "/arm-io/dcpext2", "/arm-io/dcpext2/iop-dcpext2-nub",
     "/arm-io/dart-dcpext2", 0x606e00000UL, 0x606340000UL},
    /* J614c/J616c: dcpext3, a third USB-C processor (linux t6041-j616c-usbc-dcpext3.dtsi). */
    {"dcpext3", "/dcp@306e00000", "/arm-io/dcpext3", "/arm-io/dcpext3/iop-dcpext3-nub",
     "/arm-io/dart-dcpext3", 0x306e00000UL, 0x306340000UL},
};

static const struct dcp_fw *t6041_ext_select_fw(const struct dcp_soc *soc, u32 cur)
{
    for (size_t i = 0; i < ARRAY_SIZE(t6041_exts); i++) {
        int nub = adt_path_offset(adt, t6041_exts[i].nub_path);
        if (nub < 0)
            continue;
        u32 len = 0;
        const char *uuid = adt_getprop(adt, nub, "uuid", &len);
        const struct dcp_fw *fw = dcp6_match_fw(soc, cur, uuid, len);
        if (fw)
            return fw;
    }
    return NULL;
}

/*
 * No panel (J575c Mac Studio; any T6040/T6041 board whose ADT /arm-io/disp0 is "external", as on
 * every desktop and no laptop). The internal DCP is never handed over: an older Stage 1 starts it,
 * finds nothing connected and puts it to sleep, and a kernel has no panel to drive with it anyway.
 * The external processors are left as iBoot started them, so they are handed over on their own:
 * the first one's ADT __TEXT stands in for the panel's, and its reservation is made here instead
 * of by the internal handoff.
 */
static bool t6041_headless(void *dt)
{
    (void)dt;
    if (t6041_dcpext_only())
        return true;
    int disp = adt_path_offset(adt, "/arm-io/disp0");
    return (dcp6.soc == &dcp_soc_t6041 || dcp6.soc == &dcp_soc_t6041_max) && disp >= 0 &&
           adt_getprop(adt, disp, "external", NULL);
}

/*
 * A headless T6041 DT asks for the internal DCP handoff by marking the dcp node as a sleep host
 * (apple,sleep-host-stop). Older DTs without that property keep the external-only path.
 */
static bool t6041_headless_sleep_host(void *dt)
{
    if (t6041_dcpext_only() || !t6041_headless(dt))
        return false;
    int dcp = fdt_path_offset(dt, "dcp");
    return dcp >= 0 && fdt_getprop(dt, dcp, "apple,sleep-host-stop", NULL);
}

static struct dcp6_seg t6041_headless_text;

#if defined(__ELF__) && !__STDC_HOSTED__
#define DCPEXT_XTEXT __attribute__((section(".rodata.xtext")))
#else
#define DCPEXT_XTEXT
#endif
#define DCPEXT_ENTRY AURA_XTEXT

/*
 * The text, data and heap placeholders a kernel device tree gives an external processor (node
 * `node`, `name` in the log): memory-region names three distinct, disabled, empty apple,asc-mem
 * nodes, in that order (memory-region-names). Their phandles go to ph[].
 */
DCPEXT_XTEXT static int dcpext_placeholders(void *dt, int node, const char *name, u32 ph[3])
{
    static const char mr_names[] = "text\0data\0heap";
    static const char *const parts[] = {"text", "data", "heap"};
    int len;

    const fdt32_t *mr = fdt_getprop(dt, node, "memory-region", &len);
    if (!mr || len != 3 * (int)sizeof(fdt32_t))
        bail("%s: no text, data and heap memory-region placeholders\n", name);
    for (int i = 0; i < 3; i++)
        ph[i] = fdt32_ld(&mr[i]);
    if (!ph[0] || !ph[1] || !ph[2] || ph[0] == ph[1] || ph[0] == ph[2] || ph[1] == ph[2])
        bail("%s: the memory-region placeholders are not three distinct nodes\n", name);
    const char *names = fdt_getprop(dt, node, "memory-region-names", &len);
    if (!names || len != sizeof(mr_names) || memcmp(names, mr_names, sizeof(mr_names)))
        bail("%s: memory-region-names is not text, data, heap\n", name);
    for (int i = 0; i < 3; i++) {
        int region = fdt_node_offset_by_phandle(dt, ph[i]);
        const char *status = region < 0 ? NULL : fdt_getprop(dt, region, "status", NULL);
        const fdt64_t *r = region < 0 ? NULL : fdt_getprop(dt, region, "reg", &len);
        if (!status || strcmp(status, "disabled") ||
            fdt_node_check_compatible(dt, region, "apple,asc-mem") ||
            !fdt_getprop(dt, region, "no-map", NULL) ||
            fdt_getprop(dt, region, "iommu-addresses", NULL) || !r ||
            len != 2 * (int)sizeof(fdt64_t) || fdt64_ld(r) || fdt64_ld(&r[1]) != SZ_16K)
            bail("%s: the %s placeholder is not an empty, disabled apple,asc-mem\n", name,
                 parts[i]);
    }
    return 0;
}

/*
 * The four segments iBoot left an external processor running from (ADT nub `nub`): __TEXT,
 * __DATA, __OS_LOG and its heap, with flags 1/0/0xa/2, preloaded and running. All are in DRAM;
 * __OS_LOG is a physical buffer, the others are outside kernel RAM and the carveouts and mapped
 * inside the DART window vm_base+vm_size. None overlaps another.
 */
DCPEXT_XTEXT static int dcpext_nub_segs(const char *name, int nub, u64 vm_base, u64 vm_size,
                                        struct dcp6_seg segs[DCPEXT6_SEGS])
{
    static const u32 flags[DCPEXT6_SEGS] = {SEG_FLAGS_TEXT, SEG_FLAGS_DATA, SEG_FLAGS_OSLOG,
                                            SEG_FLAGS_HEAP};
    u32 seg_len = 0, names_len = 0, preloaded, running;
    u64 dram, dram_size, ram_end;

    const struct adt_segment_ranges *ranges =
        nub < 0 ? NULL : adt_getprop(adt, nub, "segment-ranges", &seg_len);
    const char *seg_names = nub < 0 ? NULL : adt_getprop(adt, nub, "segment-names", &names_len);
    if (!ranges || seg_len != DCPEXT6_SEGS * sizeof(*ranges) || !seg_names ||
        !dcp6_seg_name_is(seg_names, names_len, SEG_TEXT, "__TEXT") ||
        !dcp6_seg_name_is(seg_names, names_len, SEG_DATA, "__DATA") ||
        !dcp6_seg_name_is(seg_names, names_len, SEG_OSLOG, "__OS_LOG") ||
        dcp6_adt_u32(nub, "pre-loaded", &preloaded) || preloaded != 1 ||
        dcp6_adt_u32(nub, "running", &running) || running != 1)
        bail("%s: iBoot did not leave its four-segment firmware loaded and running\n", name);
    if (dcp6_dram(&dram, &dram_size))
        return -1;
    ram_end = kboot_ram_base() + kboot_ram_size();
    if (ram_end < kboot_ram_base())
        bail("%s: the boot-args RAM range wraps\n", name);
    for (int i = 0; i < DCPEXT6_SEGS; i++) {
        struct adt_segment_ranges r;
        memcpy(&r, &ranges[i], sizeof(r));
        segs[i] = (struct dcp6_seg){r.phys, ALIGN_UP((u64)r.size, SZ_16K), r.remap, r.unk};
        const struct dcp6_seg *s = &segs[i];
        if (s->flags != flags[i] || !r.size || s->size > DCP6_SEG_MAX_SIZE ||
            (s->phys & (SZ_16K - 1)) || s->phys < dram || s->phys + s->size < s->phys ||
            s->phys + s->size > dram + dram_size)
            bail("%s: segment %d 0x%lx+0x%lx (flags 0x%x) is not a DRAM segment of this layout\n",
                 name, i, s->phys, s->size, s->flags);
        if (i == SEG_OSLOG) {
            if (s->remap != s->phys || s->size > DCP6_OSLOG_MAX)
                bail("%s: __OS_LOG is not a physical buffer\n", name);
        } else if (s->size > vm_size || s->remap < vm_base ||
                   s->remap - vm_base > vm_size - s->size || (s->remap & (SZ_16K - 1)) ||
                   !(s->phys + s->size <= kboot_ram_base() || s->phys >= ram_end)) {
            bail("%s: segment %d 0x%lx+0x%lx at 0x%lx is kernel RAM or outside the DVA window\n",
                 name, i, s->phys, s->size, s->remap);
        } else if (dcp6_carveout_conflict(s->phys, s->size, name)) {
            return -1;
        }
        for (int j = 0; j < i; j++)
            if (dcp6_overlaps(s->phys, s->size, segs[j].phys, segs[j].size) ||
                (i != SEG_OSLOG && j != SEG_OSLOG &&
                 dcp6_overlaps(s->remap, s->size, segs[j].remap, segs[j].size)))
                bail("%s: segments %d and %d overlap\n", name, j, i);
    }
    return 0;
}

/*
 * Describe an external processor's firmware memory in its placeholders (ph[], checked by
 * dcpext_placeholders()). __TEXT is shared with the other processors: it is the region
 * /reserved-memory/<text_name>, created here only with `add_text`, which gets this processor's
 * mapping and takes the text entry's place (the text placeholder is deleted). Data and heap fill
 * their placeholders, which are renamed <name>-data@ and <name>-heap@ and enabled. The
 * iommu-addresses are in the alias form of the DART window at vm_base. Then
 * apple,firmware-version and apple,firmware-compat. Any failure leaves `dt` half-written.
 */
DCPEXT_XTEXT static int dcpext_fill_mem(void *dt, const char *dt_path, const char *name,
                                        const struct dcp6_seg segs[DCPEXT6_SEGS], const u32 ph[3],
                                        const char *text_name, bool add_text, u64 vm_base)
{
    static const char *const parts[] = {"text", "data", "heap"};
    static const int seg_index[] = {SEG_TEXT, SEG_DATA, SEG_3};
    const struct dcp6_seg *text = &segs[SEG_TEXT];
    int node;

    u32 owner = dcp6_phandle(dt, dt_path);
    if (!owner)
        return -1;
    int shared = dcp6_find_resv(dt, text_name, text->phys, text->size);
    if (shared < 0 && add_text) {
        if (dcp6_resv_conflict(dt, text->phys, text->size, text_name) ||
            !dcp6_add_resv(dt, text_name, text->phys, text->size, "apple,asc-mem"))
            return -1;
        shared = dcp6_find_resv(dt, text_name, text->phys, text->size);
    }
    if (shared < 0)
        bail("%s: no /reserved-memory/%s for the shared __TEXT\n", name, text_name);
    if (fdt_node_check_compatible(dt, shared, "apple,asc-mem") ||
        dcp6_append_iommu_addr(dt, shared, owner, vm_base, text->remap - vm_base, text->size))
        return -1;
    shared = dcp6_find_resv(dt, text_name, text->phys, text->size);
    u32 shared_ph = shared < 0 ? 0 : fdt_get_phandle(dt, shared);
    if (!shared_ph)
        return -1;
    for (int i = 1; i < 3; i++) {
        const struct dcp6_seg *s = &segs[seg_index[i]];
        char region_name[64];
        fdt64_t region_reg[2] = {cpu_to_fdt64(s->phys), cpu_to_fdt64(s->size)};
        if (dcp6_resv_conflict(dt, s->phys, s->size, name))
            return -1;
        snprintf(region_name, sizeof(region_name), "%s-%s@%lx", name, parts[i], s->phys);
        int region = fdt_node_offset_by_phandle(dt, ph[i]);
        if (region < 0 || fdt_set_name(dt, region, region_name))
            return -1;
        region = fdt_node_offset_by_phandle(dt, ph[i]);
        if (region < 0 || fdt_setprop(dt, region, "reg", region_reg, sizeof(region_reg)) ||
            dcp6_append_iommu_addr(dt, region, owner, vm_base, s->remap - vm_base, s->size) ||
            fdt_setprop_string(dt, region, "status", "okay"))
            return -1;
    }
    fdt32_t mr_new[3] = {cpu_to_fdt32(shared_ph), cpu_to_fdt32(ph[1]), cpu_to_fdt32(ph[2])};
    node = fdt_path_offset(dt, dt_path);
    if (node < 0 || fdt_setprop(dt, node, "memory-region", mr_new, sizeof(mr_new)))
        return -1;
    int placeholder = fdt_node_offset_by_phandle(dt, ph[0]);
    if (placeholder < 0 || fdt_del_node(dt, placeholder))
        return -1;
    node = fdt_path_offset(dt, dt_path);
    if (node < 0 || firmware_set_fdt(dt, node, "apple,firmware-version", dcp6_fw_release()) ||
        firmware_set_fdt(dt, fdt_path_offset(dt, dt_path), "apple,firmware-compat",
                         dcp6_fw_release()))
        return -1;
    return 0;
}

DCPEXT_XTEXT static int t6041_ext_fill(void *dt, const struct t6041_ext *ext)
{
    u64 coproc, dart;
    int node = fdt_path_offset(dt, ext->dt_path), len;
    const fdt64_t *reg;
    const fdt32_t *iommu;
    u32 ph[3];

    /* A DT without #451's external nodes is an ordinary internal-only boot. */
    if (node < 0)
        return 1;
    if (fdt_node_check_compatible(dt, node, "apple,t6041-dcpext") ||
        dcp6_status_disabled(dt, node, ext->name) || dcp6_adt_reg(ext->adt_path, 0, &coproc) ||
        coproc != ext->coproc || dcp6_adt_reg(ext->dart_path, 0, &dart) || dart != ext->dart)
        return -1;
    reg = fdt_getprop(dt, node, "reg", &len);
    if (!reg || len < 2 * (int)sizeof(fdt64_t) || fdt64_ld(reg) != coproc)
        return -1;
    iommu = fdt_getprop(dt, node, "iommus", &len);
    if (!iommu || len != 2 * (int)sizeof(fdt32_t) || fdt32_ld(&iommu[1]) != 23)
        return -1;
    int dart_node = fdt_node_offset_by_phandle(dt, fdt32_ld(iommu));
    if (dart_node < 0 || fdt_node_check_compatible(dt, dart_node, "apple,t8110-dart") ||
        dcp6_status_disabled(dt, dart_node, ext->name))
        return -1;
    reg = fdt_getprop(dt, dart_node, "reg", &len);
    if (!reg || len < 2 * (int)sizeof(fdt64_t) || fdt64_ld(reg) != dart)
        return -1;
    if (dcpext_placeholders(dt, node, ext->name, ph))
        return -1;

    int nub = adt_path_offset(adt, ext->nub_path);
    u32 uuid_len = 0;
    const char *ext_uuid = nub < 0 ? NULL : adt_getprop(adt, nub, "uuid", &uuid_len);
    if (dcp6.fw && dcp6.fw->uuid &&
        (!ext_uuid || uuid_len != strlen(dcp6.fw->uuid) + 1 ||
         memcmp(ext_uuid, dcp6.fw->uuid, uuid_len)))
        bail("%s: ADT image uuid is not %s\n", ext->name, dcp6.fw->uuid);
    struct dcp6_seg segs[DCPEXT6_SEGS];
    if (dcpext_nub_segs(ext->name, nub, DCP6_DART_VM_BASE, DCP6_DART_VM_SIZE, segs))
        return -1;
    /* The external processors and the internal DCP share immutable TEXT. */
    const struct dcp6_seg *shared_text = NULL;
    if (dcp6.seg_text >= 0 && dcp6.seg_text < dcp6.nsegs) {
        shared_text = &dcp6.segs[dcp6.seg_text];
    } else if (t6041_headless(dt)) {
        if (!t6041_headless_text.phys)
            t6041_headless_text = segs[SEG_TEXT];
        shared_text = &t6041_headless_text;
    }
    if (!shared_text || segs[SEG_TEXT].phys != shared_text->phys ||
        segs[SEG_TEXT].size != shared_text->size)
        bail("%s: __TEXT 0x%lx+0x%lx is not the shared 0x%lx+0x%lx\n", ext->name,
             segs[SEG_TEXT].phys, segs[SEG_TEXT].size, shared_text ? shared_text->phys : 0,
             shared_text ? shared_text->size : 0);

    /*
     * TEXT is the panel's own region: give it this processor's mapping and
     * point the text entry at it, as dcpext6 does, instead of describing the
     * same memory a second time. The text placeholder is then deleted.
     */
    char text_name[64];
    snprintf(text_name, sizeof(text_name), "dcp-text@%lx", segs[SEG_TEXT].phys);
    if (dcpext_fill_mem(dt, ext->dt_path, ext->name, segs, ph, text_name, t6041_headless(dt),
                        DCP6_DART_VM_BASE))
        return -1;
    if (dcp6.fw && dcp6.fw->disp0_clocks) {
        if (fdt_setprop_string(dt, fdt_path_offset(dt, ext->dt_path), "apple,firmware-uuid",
                               dcp6.fw->uuid) ||
            fdt_setprop_empty(dt, fdt_path_offset(dt, ext->dt_path), "apple,clock-ids"))
            return -1;
    }
    return 0;
}

/*
 * Headless: with no internal handoff, nothing else enables the display subsystem the external
 * chains join (alias disp0, of compatible `compat`), nor its own DART (disp0's, which iBoot leaves
 * locked). Enable both once an external processor has its firmware memory; the kernel's gate then
 * enables that processor's chain.
 * After an internal handoff (`enable` false) the kernel's gate enables them with the DCP, and only
 * the framebuffer region is added here.
 */
DCPEXT_ENTRY static int dcp6_headless_display_fb(void *dt, const char *compat, bool enable)
{
    int display = fdt_path_offset(dt, "disp0");
    int len;
    const fdt32_t *iommu = display < 0 ? NULL : fdt_getprop(dt, display, "iommus", &len);
    if (display < 0 || fdt_node_check_compatible(dt, display, compat) || !iommu ||
        len != 2 * (int)sizeof(fdt32_t) || dcp6_status_disabled(dt, display, "display subsystem"))
        return -1;
    int dart = fdt_node_offset_by_phandle(dt, fdt32_ld(iommu));
    if (dart < 0 || fdt_node_check_compatible(dt, dart, "apple,t8110-dart") ||
        dcp6_status_disabled(dt, dart, "display subsystem DART") ||
        (enable && !t6041_dcpext_only() && fdt_setprop_string(dt, dart, "status", "okay")))
        return -1;
    if (!enable && fdt_stringlist_search(dt, display, "memory-region-names", "framebuffer") >= 0)
        return 0;

    /*
     * The DRM aperture: iBoot's dummy boot framebuffer, as the other handoffs give /vram. There
     * is no /vram here (the ADT has no internal panel to scan out).
     */
    u64 fb = kboot_fb_base();
    u64 fb_size = ALIGN_UP(dcp6_fb_size(), SZ_16K);
    char name[48];
    snprintf(name, sizeof(name), "framebuffer@%lx", fb);
    if (!fb || !fb_size || dcp6_resv_conflict(dt, fb, fb_size, name))
        return -1;
    fdt32_t region = cpu_to_fdt32(dcp6_add_resv(dt, name, fb, fb_size, "framebuffer"));
    display = fdt_path_offset(dt, "disp0");
    if (!region || display < 0)
        return -1;
    if (enable ? fdt_setprop(dt, display, "memory-region", &region, 4) ||
                     fdt_setprop_string(dt, display, "memory-region-names", "framebuffer")
               : fdt_appendprop(dt, display, "memory-region", &region, 4) ||
                     fdt_appendprop_string(dt, display, "memory-region-names", "framebuffer"))
        return -1;
    if (!enable)
        return 0;
    display = fdt_path_offset(dt, "disp0");
    return display < 0 ? -1 : fdt_setprop_string(dt, display, "status", "okay");
}

DCPEXT_ENTRY static int dcp6_headless_display(void *dt, const char *compat)
{
    return dcp6_headless_display_fb(dt, compat, true);
}

DCPEXT_ENTRY static void t6041_ext_handoffs(void *dt)
{
    int panel = fdt_path_offset(dt, "dcp");
    bool panel_handoff = panel >= 0 && fdt_getprop(dt, panel, dcp6.soc->marker, NULL);
    bool published = false;
    t6041_headless_text = (struct dcp6_seg){0};
    if (!panel_handoff) {
        if (!t6041_headless(dt))
            return;
        dlog("no internal display handoff (no panel): external processors only\n");
    }
    for (size_t i = 0; i < ARRAY_SIZE(t6041_exts); i++) {
        void *scratch = dcp6_scratch(dt);
        if (!scratch)
            return;
        int ret = t6041_ext_fill(scratch, &t6041_exts[i]);
        if (ret) {
            if (ret < 0)
                dlog("%s firmware memory refused; placeholder remains disabled\n",
                     t6041_exts[i].name);
            free(scratch);
            continue;
        }
        if (!dcp6_commit(dt, scratch)) {
            dlog("%s firmware memory published; processor remains disabled\n", t6041_exts[i].name);
            published = true;
        }
    }
    if (!t6041_headless(dt) || (!published && !panel_handoff))
        return;
    void *scratch = dcp6_scratch(dt);
    if (!scratch)
        return;
    if (dcp6_headless_display_fb(scratch, dcp6.soc->disp_compat, !panel_handoff)) {
        dlog("display subsystem %s\n", panel_handoff ? "framebuffer not added"
                                                     : "not enabled; the external processors "
                                                       "stay disabled");
        free(scratch);
    } else if (!dcp6_commit(dt, scratch)) {
        dlog("%s\n", panel_handoff         ? "no panel: display subsystem framebuffer added"
                     : t6041_dcpext_only() ? "display subsystem enabled for the external processors"
                                           : "display subsystem and its DART enabled for the "
                                             "external processors");
    }
}

/* ---- external display processors the ADT describes ---- */

/*
 * The ESP Stage 2 hands external display processors over (dt_set_dcpext_handoff(), kboot.h) and
 * keeps the memory of every one the ADT describes that it does not hand over while it may still
 * run as iBoot left it: its firmware segments and the page tables of the DARTs it and its pipe use
 * (dt_keep_dcpext()). A Stage 1 has no room for either: it withdraws what the input tree promised
 * of them and boots only if none may run. The only register accesses are guarded reads of PMGR
 * power states and, in the ESP Stage 2 once a processor's power is checked, of the DARTs the ADT
 * and the device tree point at and their tables.
 */

static const struct dcp_soc dcp_soc_dcpext = {.name = "dcpext"};

/*
 * External display processors whose handoff this boot's ADT describes completely, by block: the
 * device tree compatible of the processor, and of the display subsystem its pipe joins on a board
 * with no panel. A later SoC whose processor lists one of these as a fallback compatible is the
 * same block and needs no entry.
 */
static const struct {
    const char *dcpext, *display;
} dcpext_blocks[] = {
    {"apple,t8132-dcpext", "apple,t8132-display-subsystem"},
};

#define DCPEXT_MAX        8
#define DCPEXT_TABLES_MAX 256
#define DCPEXT_REFS_MAX   8

/* The page-table pages of the DARTs an external processor uses, as iBoot left them */
struct dcpext_tables {
    int n;
    u64 page[DCPEXT_TABLES_MAX];
};

/* The processors handed over in this boot, and the keep's scratch (ESP Stage 2 only) */
static struct {
    int nhanded;
    u64 handed[DCPEXT_MAX]; /* their address: ADT and device tree reg[0] */
#ifdef ESP_STAGE2
    struct dcpext_tables tables; /* one processor's table pages to keep from the OS */
#endif
} dcpext_kept;

/* An ADT string property (device_type) is `want` */
DCPEXT_XTEXT static bool dcpext_adt_is(int node, const char *prop, const char *want)
{
    u32 len = 0;
    size_t n = strlen(want);
    const char *v = adt_getprop(adt, node, prop, &len);
    return v && len > n && !memcmp(v, want, n) && !v[n];
}

/*
 * Whether PMGR device g is off and nothing above it may run: g and every device above it (either
 * parent, up to the first virtual one) are off, a device under one that is off being off whatever
 * its own state reads. A device at the top is off when it is power-gated, targeted so and not
 * under automatic power management. On the T8132 an external processor's clock-gate is its CPU
 * domain, under its pipe's FE and SYS domains: its CPU being off says nothing of the pipe, which
 * may still scan out and walk its DART. So a processor's own clock-gate (depth 0) with no physical
 * device above it is not off: nothing tells its pipe's power (dcpext_powered() asks the same).
 * Read only, guarded; what cannot be resolved or read is not off.
 */
DCPEXT_XTEXT static bool dcpext_chain_off(const struct pmgr_gate *g, int depth)
{
    int above = 0;

    if (!g->found || g->virt || !g->psreg || depth >= DCP6_GATE_DEPTH)
        return false;
    for (int p = 0; p < 2; p++) {
        struct pmgr_gate parent;
        if (!g->parent[p] || g->parent[p] == g->id) /* a device listed as its own parent */
            continue;
        if (pmgr_device_gate(g->die, g->parent[p], &parent) < 0)
            return false;
        if (parent.virt)
            continue;
        if (!dcpext_chain_off(&parent, depth + 1))
            return false;
        above++;
    }
    if (above)
        return true; /* under devices that are off */
    if (!depth)
        return false; /* a processor with no pipe domain above it: its pipe may run */
    int guard = dcp6_guard_begin();
    u32 ps = read32(g->psreg);
    if (dcp6_guard_end(guard))
        return false;
    /* Power-gated (state 0) and targeted so */
    return !FIELD_GET(PMGR_PS_TARGET, ps) && !FIELD_GET(PMGR_PS_ACTUAL, ps) &&
           !(ps & PMGR_AUTO_ENABLE);
}

/*
 * Cell count of /arm-io/<name>'s ADT clock-gates property, or -1 if absent, empty, not a whole
 * number of 32-bit cells, or over DCP6_GATES_MAX cells. Sets *bytes to the property length when
 * present. pmgr_adt_gate() truncates trailing bytes, so callers validate the whole list first.
 */
DCPEXT_XTEXT static int dcpext_clock_gates(const char *name, char *path, size_t path_len,
                                           u32 *bytes)
{
    u32 len = 0;
    int node;

    *bytes = 0;
    if (snprintf(path, path_len, "/arm-io/%s", name) >= (int)path_len)
        return -1;
    node = adt_path_offset(adt, path);
    if (node < 0 || !adt_getprop(adt, node, "clock-gates", &len))
        return -1;
    *bytes = len;
    if (!len || len % sizeof(u32) || len / sizeof(u32) > DCP6_GATES_MAX)
        return -1;
    return (int)(len / sizeof(u32));
}

/*
 * /arm-io/<name> provably does not run, nor its pipe: its ADT clock-gates list is well-formed and
 * non-empty, and each entry is under physical PMGR devices (its pipe's domains) and off with
 * everything above it (dcpext_chain_off()). Without valid clock-gates, with one that has no
 * physical device above it, or with one that is on or cannot be read, it may.
 */
DCPEXT_XTEXT static bool dcpext_not_running(const char *name)
{
    char path[DCP6_NAME_LEN + 16];
    u32 bytes;
    int ngates = dcpext_clock_gates(name, path, sizeof(path), &bytes);

    if (ngates < 0)
        return false;
    for (u32 n = 0; n < (u32)ngates; n++) {
        struct pmgr_gate g;
        if (pmgr_adt_gate(path, "clock-gates", n, &g) < 0 || !dcpext_chain_off(&g, 0))
            return false;
    }
    return true;
}

#ifdef ESP_STAGE2
/* reg[idx] of /arm-io/<child>, address and size (if `size`), with the /arm-io ranges applied */
DCPEXT_XTEXT static int dcpext_adt_reg_at(int child, int idx, u64 *addr, u64 *size)
{
    const char *name = adt_get_name(adt, child);
    char path[DCP6_NAME_LEN * 2];
    int trace[8];

    if (!name || snprintf(path, sizeof(path), "/arm-io/%s", name) >= (int)sizeof(path) ||
        adt_path_offset_trace(adt, path, trace) < 0)
        return -1;
    return adt_get_reg(adt, trace, "reg", idx, addr, size);
}

/* reg[0] of /arm-io/<child>, with the /arm-io ranges applied */
DCPEXT_XTEXT static int dcpext_adt_reg(int child, u64 *addr)
{
    return dcpext_adt_reg_at(child, 0, addr, NULL);
}

/* The /arm-io child or grandchild whose AAPL,phandle is `ph`, and its parent */
DCPEXT_XTEXT static int dcpext_adt_phandle(u32 ph, int *parent)
{
    int io = adt_path_offset(adt, "/arm-io"), child = io;
    u32 v;

    if (io < 0 || !ph)
        return -1;
    ADT_FOREACH_CHILD(adt, child)
    {
        if (!dcp6_adt_u32(child, "AAPL,phandle", &v) && v == ph) {
            *parent = io;
            return child;
        }
        int kid = child;
        ADT_FOREACH_CHILD(adt, kid)
        {
            if (!dcp6_adt_u32(kid, "AAPL,phandle", &v) && v == ph) {
                *parent = child;
                return kid;
            }
        }
    }
    return -1;
}

/*
 * A DART stream from an iommu-parent phandle: a dart-mapper whose reg is the stream, under a
 * dart,t8110 DART. Returns the DART's offset.
 */
DCPEXT_XTEXT static int dcpext_adt_stream(u32 ph, u32 *sid)
{
    int dart, mapper = dcpext_adt_phandle(ph, &dart);
    if (mapper < 0 || !dcpext_adt_is(mapper, "device_type", "dart-mapper") ||
        dcp6_adt_u32(mapper, "reg", sid) || !adt_is_compatible(adt, dart, "dart,t8110"))
        return -1;
    return dart;
}
#endif /* ESP_STAGE2 */

/* reg[0] of a device tree node whose parent has 2 address and 2 size cells */
DCPEXT_XTEXT static int dcpext_dt_reg(void *dt, int node, u64 *addr)
{
    int len, parent = node < 0 ? node : fdt_parent_offset(dt, node);
    const fdt64_t *reg = parent < 0 ? NULL : fdt_getprop(dt, node, "reg", &len);
    if (!reg || len < 2 * (int)sizeof(fdt64_t) || fdt_address_cells(dt, parent) != 2 ||
        fdt_size_cells(dt, parent) != 2)
        return -1;
    *addr = fdt64_ld(reg);
    return 0;
}

#ifdef ESP_STAGE2
/* The power states a processor's clock-gates resolve to: each gate, then its parents */
struct dcpext_ps {
    u64 addr;
    const char *name;
    bool gate; /* the processor's own device: requested is enough */
};

/*
 * Add gate g and every parent above it (both PMGR parents of each device) up to the first virtual
 * one. A register seen both as a gate and as a parent must be on.
 */
DCPEXT_XTEXT static int dcpext_ps_add(struct dcpext_ps *ps, int *n, const struct pmgr_gate *g,
                                      int depth, const char *name, u32 i)
{
    if (!g->found || (!depth && g->virt) || depth >= DCP6_GATE_DEPTH)
        bail("%s: clock-gates[%u] does not resolve to PMGR power states\n", name, i);
    if (g->virt)
        return 0;
    if (!g->psreg)
        bail("%s: %.16s has no power state register\n", name, g->name);
    int k;
    for (k = 0; k < *n && ps[k].addr != g->psreg; k++)
        ;
    if (k == *n) {
        if (*n >= DCP6_PS_MAX)
            bail("%s: clock-gates[%u] resolves to more than %d power states\n", name, i,
                 DCP6_PS_MAX);
        ps[(*n)++] = (struct dcpext_ps){g->psreg, g->name, !depth};
    } else if (depth) {
        ps[k].gate = false;
    }
    for (int p = 0; p < 2; p++) {
        struct pmgr_gate parent;
        if (!g->parent[p] || g->parent[p] == g->id) /* a device listed as its own parent */
            continue;
        if (pmgr_device_gate(g->die, g->parent[p], &parent) < 0)
            bail("%s: a parent of clock-gates[%u] is not in the PMGR table\n", name, i);
        if (dcpext_ps_add(ps, n, &parent, depth + 1, name, i))
            return -1;
    }
    return 0;
}

/*
 * /arm-io/<name> is powered as iBoot leaves a processor it started: each PMGR device its ADT
 * clock-gates name is requested (the hardware gates an idle processor's CPU domain by itself), and
 * each parent above it, through both parents of every device, up to the first virtual one, is on
 * (DISPEXTn_CPU, then _FE and _SYS on the T8132): those parents are its pipe's domains, so its
 * pipe's DART may be read only once there is one. Through the ADT's PMGR table; the power state
 * registers are only read, guarded. `what` names it in the log.
 */
DCPEXT_XTEXT static int dcpext_powered(const char *name, const char *what)
{
    struct dcpext_ps ps[DCP6_PS_MAX];
    char path[DCP6_NAME_LEN + 16];
    u32 val[DCP6_PS_MAX], bytes;
    int n = 0, ngates = dcpext_clock_gates(name, path, sizeof(path), &bytes);

    if (ngates < 0) {
        if (bytes)
            bail("%s: ADT clock-gates is malformed (%u bytes)\n", what, bytes);
        bail("%s: no ADT clock-gates to check its power by\n", what);
    }
    for (u32 i = 0; i < (u32)ngates; i++) {
        struct pmgr_gate g;
        if (pmgr_adt_gate(path, "clock-gates", i, &g) < 0)
            bail("%s: clock-gates[%u] could not be read\n", what, i);
        if (dcpext_ps_add(ps, &n, &g, 0, what, i))
            return -1;
    }
    if (!n)
        bail("%s: no ADT clock-gates to check its power by\n", what);

    int guard = dcp6_guard_begin();
    for (int i = 0; i < n; i++)
        val[i] = read32(ps[i].addr);
    if (dcp6_guard_end(guard))
        bail("%s: reading its power state faulted\n", what);
    bool above = false;
    for (int i = 0; i < n; i++) {
        above |= !ps[i].gate;
        if (ps[i].gate ? !dcp6_ps_on(val[i]) : FIELD_GET(PMGR_PS_ACTUAL, val[i]) != PMGR_PS_ACTIVE)
            bail("%s: %.16s is not %s (0x%x)\n", what, ps[i].name, ps[i].gate ? "requested" : "on",
                 val[i]);
    }
    if (!above)
        bail("%s: no PMGR device above its clock-gates: its pipe's power is not known\n", what);
    return 0;
}

/* A 16K table page inside the ADT's DRAM */
DCPEXT_XTEXT static bool dcpext_table_in_dram(u64 page, u64 dram_base, u64 dram_size)
{
    return dram_size >= SZ_16K && !(page & (SZ_16K - 1)) && page >= dram_base &&
           page - dram_base <= dram_size - SZ_16K;
}

/*
 * Whether a 16K page (`noun` in the log: a DART table page, a firmware page) is already kept from
 * the OS: 1 if a /memreserve/ entry or an enabled no-map /reserved-memory node holds all of it, 0
 * if nothing overlaps it, -1 (logged) on a partial overlap or an overlap with a reservation the OS
 * may map.
 */
DCPEXT_XTEXT static int dcpext_page_kept(void *dt, u64 page, const char *what, const char *noun)
{
    int n = fdt_num_mem_rsv(dt), kept = 0;
    for (int i = 0; i < n; i++) {
        u64 a, sz;
        if (fdt_get_mem_rsv(dt, i, &a, &sz) || !dcp6_overlaps(page, SZ_16K, a, sz))
            continue;
        if (sz < SZ_16K || a + sz < a || page < a || page - a > sz - SZ_16K)
            bail("%s: %s 0x%lx straddles /memreserve/ 0x%lx+0x%lx\n", what, noun, page, a, sz);
        kept = 1;
    }
    int resv = fdt_path_offset(dt, "/reserved-memory"), node;
    if (resv < 0)
        return kept;
    fdt_for_each_subnode(node, dt, resv)
    {
        const char *status = fdt_getprop(dt, node, "status", NULL);
        int len;
        const fdt64_t *reg = fdt_getprop(dt, node, "reg", &len);
        if ((status && !strcmp(status, "disabled")) || !reg || len <= 0)
            continue;
        for (int k = 0; (k + 2) * (int)sizeof(fdt64_t) <= len; k += 2) {
            u64 a = fdt64_ld(&reg[k]), sz = fdt64_ld(&reg[k + 1]);
            if (!dcp6_overlaps(page, SZ_16K, a, sz))
                continue;
            if (sz < SZ_16K || a + sz < a || page < a || page - a > sz - SZ_16K ||
                !fdt_getprop(dt, node, "no-map", NULL))
                bail("%s: %s 0x%lx overlaps /reserved-memory/%s\n", what, noun, page,
                     fdt_get_name(dt, node, NULL));
            kept = 1;
        }
    }
    return kept;
}

/* ---- the memory of an external processor that is not handed over ---- */

/*
 * Add a table page to `t` if it is a 16K page in DRAM outside the memory carveouts (which are not
 * DART table memory, and need not read back as they are), and `t` has room; returns whether it is
 * in `t` (then it may be read). Any other page is counted in *missed.
 */
DCPEXT_XTEXT static bool dcpext_keep_page(struct dcpext_tables *t, u64 page, u64 dram_base,
                                          u64 dram_size, int *missed)
{
    if (!dcpext_table_in_dram(page, dram_base, dram_size)) {
        (*missed)++;
        return false;
    }
    for (size_t j = 0; j < mcc_carveout_count; j++)
        if (dcp6_overlaps(page, SZ_16K, mcc_carveouts[j].base, mcc_carveouts[j].size)) {
            (*missed)++;
            return false;
        }
    for (int i = 0; i < t->n; i++)
        if (t->page[i] == page)
            return true;
    if (t->n >= DCPEXT_TABLES_MAX) {
        (*missed)++;
        return false;
    }
    t->page[t->n++] = page;
    return true;
}

/*
 * The table pages of every enabled stream of a DART that translates through a valid root, locked
 * or not and whatever else its TCR says (nothing is refused here): the root and the pages its valid
 * entries point at, into `t`. A four-level stream's lower levels are not followed (counted in
 * *missed, as is every page dcpext_keep_page() does not take).
 */
DCPEXT_XTEXT static void dcpext_keep_dart_inner(u64 dart, struct dcpext_tables *t, u64 dram_base,
                                                u64 dram_size, int *missed)
{
    u32 sids = FIELD_GET(DART_T8110_PARAMS4_NUM_SIDS, read32(dart + DART_T8110_PARAMS4));

    if (sids > DART_T8110_STREAMS_REG_MAX) {
        (*missed)++;
        sids = DART_T8110_STREAMS_REG_MAX;
    }
    for (u32 sid = 0; sid < sids; sid++) {
        if (!(read32(dart + DART_T8110_ENABLE_STREAMS + 4 * (sid / 32)) & BIT(sid % 32)))
            continue;
        u32 tcr = read32(dart + DART_T8110_TCR(sid));
        u32 ttbr = read32(dart + DART_T8110_TTBR(sid));
        if (!(tcr & DART_T8110_TCR_TRANSLATE) || !(ttbr & DART_T8110_TTBR_VALID))
            continue;
        if (tcr & DART_T8110_TCR_FOUR_LEVEL)
            (*missed)++;
        u64 l1 = (u64)FIELD_GET(DART_T8110_TTBR_ADDR, ttbr) << DART_T8110_TTBR_SHIFT;
        if (!dcpext_keep_page(t, l1, dram_base, dram_size, missed))
            continue;
        for (u64 i = 0; i < DART_ENTRIES; i++) {
            u64 e1 = read64(l1 + 8 * i);
            if (e1 & DART_PTE_VALID)
                dcpext_keep_page(t, (e1 & DART_PTE_ADDR) << DART_PTE_SHIFT, dram_base, dram_size,
                                 missed);
        }
    }
}

/* dcpext_keep_dart_inner(), guarded: a DART that faults adds nothing (logged, counted) */
DCPEXT_XTEXT static void dcpext_keep_dart(u64 dart, struct dcpext_tables *t, const char *what,
                                          int *missed)
{
    u64 dram_base, dram_size;
    int before = t->n;

    if (dcp6_dram(&dram_base, &dram_size)) {
        (*missed)++;
        return;
    }
    int guard = dcp6_guard_begin();
    dcpext_keep_dart_inner(dart, t, dram_base, dram_size, missed);
    if (dcp6_guard_end(guard)) {
        t->n = before;
        (*missed)++;
        dlog("%s: reading DART 0x%lx or its tables faulted: none of its tables kept\n", what, dart);
    }
}

/* A DART stream the ADT gives a device: its DART's address, the stream, and whether a pipe's */
struct dcpext_ref {
    u64 dart;
    u32 sid;
    bool pipe;
};

/*
 * Add each stream ADT node `src`'s iommu-parent names (a list of mapper phandles) to refs[] (n of
 * them) once, marked `pipe` for a pipe's. A list that is missing, empty or not whole phandles, a
 * phandle that does not resolve to a stream of an ADT dart,t8110, and a stream past
 * DCPEXT_REFS_MAX are logged and counted in *missed: the DARTs it uses are then not all known.
 */
DCPEXT_XTEXT static void dcpext_adt_refs(int src, struct dcpext_ref *refs, int *n, bool pipe,
                                         const char *what, int *missed)
{
    const char *name = adt_get_name(adt, src);
    u32 len = 0;
    const u8 *phs = adt_getprop(adt, src, "iommu-parent", &len);

    if (!phs || !len || len % sizeof(u32)) {
        dlog("%s: %s has no iommu-parent list: its DARTs are not known\n", what, name);
        (*missed)++;
        return;
    }
    for (u32 i = 0; i < len; i += sizeof(u32)) {
        struct dcpext_ref r = {.pipe = pipe};
        u32 ph;
        int k;
        memcpy(&ph, phs + i, sizeof(ph));
        int dart = dcpext_adt_stream(ph, &r.sid);
        if (dart < 0 || dcpext_adt_reg(dart, &r.dart)) {
            dlog("%s: %s iommu-parent[%u] is not a DART stream\n", what, name, i / 4);
            (*missed)++;
            continue;
        }
        for (k = 0; k < *n && (refs[k].dart != r.dart || refs[k].sid != r.sid); k++)
            ;
        if (k < *n)
            refs[k].pipe |= pipe;
        else if (*n < DCPEXT_REFS_MAX)
            refs[(*n)++] = r;
        else
            (*missed)++;
    }
}

/* Whether a reg range of ADT /arm-io child `node`, with the /arm-io ranges applied, holds addr */
DCPEXT_XTEXT static bool dcpext_adt_holds(int node, u64 addr)
{
    u64 base, size;

    for (int i = 0; i < 16 && !dcpext_adt_reg_at(node, i, &base, &size); i++)
        if (addr >= base && addr - base < size)
            return true;
    return false;
}

/*
 * The pipe of the processor at ADT /arm-io child `child`: the one /arm-io child of device_type
 * `type` (ext-display-subsystem; display-subsystem for the internal DCP) whose register ranges
 * hold the processor's reg[0] (the T8132 ADT's dispextN reg[3] holds dcpextN's, as disp0's holds
 * dcp's). Its FE and SYS power domains are the processor's clock-gate's PMGR parents, which
 * dcpext_powered() checks. -1 (logged) if no such node, or more than one, holds it.
 */
DCPEXT_XTEXT static int dcpext_adt_pipe(int child, const char *type, const char *what)
{
    int node = adt_path_offset(adt, "/arm-io"), pipe = -1, n = 0;
    u64 coproc;

    if (node < 0 || dcpext_adt_reg(child, &coproc))
        bail("%s: no ADT registers to find its pipe by\n", what);
    ADT_FOREACH_CHILD(adt, node)
    {
        if (dcpext_adt_is(node, "device_type", type) && dcpext_adt_holds(node, coproc)) {
            pipe = node;
            n++;
        }
    }
    if (n != 1)
        bail("%s: %d ADT %s nodes hold it: its pipe is not known\n", what, n, type);
    return pipe;
}

/*
 * The DART streams the external processor at ADT /arm-io child `child` and its pipe use, all from
 * the ADT, whatever the device tree has: its own iommu-parent's and its pipe's
 * (dcpext_adt_pipe()), into refs[]. Returns how many; *pipe is the pipe, or -1. What cannot be
 * found is logged and counted in *missed. No register is read.
 */
DCPEXT_XTEXT static int dcpext_adt_supply(int child, struct dcpext_ref *refs, int *pipe,
                                          const char *what, int *missed)
{
    int n = 0;

    dcpext_adt_refs(child, refs, &n, false, what, missed);
    *pipe = dcpext_adt_pipe(child, "ext-display-subsystem", what);
    if (*pipe < 0)
        (*missed)++;
    else
        dcpext_adt_refs(*pipe, refs, &n, true, what, missed);
    return n;
}

/* The DARTs of refs[] (n of them), each once, into darts[]; returns how many */
DCPEXT_XTEXT static int dcpext_ref_darts(const struct dcpext_ref *refs, int n, u64 *darts)
{
    int nd = 0;

    for (int i = 0; i < n; i++) {
        int k;
        for (k = 0; k < nd && darts[k] != refs[i].dart; k++)
            ;
        if (k == nd)
            darts[nd++] = refs[i].dart;
    }
    return nd;
}

/*
 * The DARTs whose tables an external processor that is not handed over may use
 * (dcpext_adt_supply()), each once. What cannot be found is counted in *missed.
 */
DCPEXT_XTEXT static int dcpext_keep_darts(int child, u64 *darts, const char *what, int *missed)
{
    struct dcpext_ref refs[DCPEXT_REFS_MAX];
    int pipe;

    return dcpext_ref_darts(refs, dcpext_adt_supply(child, refs, &pipe, what, missed), darts);
}

/*
 * Keep the 16K pages around [base, base + size) from the OS: each one in the RAM the OS gets that
 * no reservation holds yet is reserved no-map as /reserved-memory/<prefix>@<address>, consecutive
 * ones as one node unless `per_page`. A page a reservation holds in part (or a wrapping
 * reservation), or one that cannot be reserved, is logged, left and counted in *missed; the others
 * are kept all the same. Returns how many pages were reserved.
 */
DCPEXT_XTEXT static int dcpext_keep_range(void *dt, u64 base, u64 size, const char *what,
                                          const char *noun, const char *prefix, bool per_page,
                                          int *missed)
{
    u64 ram_min = kboot_ram_base(), ram_max = kboot_ram_base() + kboot_ram_size();
    u64 start = base & ~(u64)(SZ_16K - 1), end = ALIGN_UP(base + size, SZ_16K), run = 0,
        run_end = 0;
    int pages = 0;

    for (u64 page = start; page <= end; page += SZ_16K) {
        bool in_ram = page < end && page + SZ_16K > ram_min && page < ram_max;
        int kept = in_ram ? dcpext_page_kept(dt, page, what, noun) : 1;
        if (kept < 0)
            (*missed)++;
        bool need = in_ram && kept == 0;
        if (need && run_end == page && !per_page) {
            run_end += SZ_16K;
            continue;
        }
        if (run_end > run) {
            char name[48];
            snprintf(name, sizeof(name), "%s@%lx", prefix, run);
            if (dcp6_add_resv(dt, name, run, run_end - run, "apple,asc-mem")) {
                pages += (run_end - run) / SZ_16K;
            } else {
                dlog("%s: cannot reserve %s 0x%lx+0x%lx\n", what, noun, run, run_end - run);
                (*missed)++;
            }
        }
        run = run_end = need ? page : 0;
        if (need)
            run_end += SZ_16K;
    }
    return pages;
}

/*
 * Keep each firmware segment of the ADT nub of /arm-io/<name> (__TEXT, __DATA, __OS_LOG, heaps:
 * every one, whatever its flags) from the OS where it is in its RAM. Returns how many pages were
 * reserved; a segment list (logged) or segment that cannot be kept is counted in *missed.
 */
DCPEXT_XTEXT static int dcpext_keep_segments(void *dt, const char *name, const char *what,
                                             int *missed)
{
    char nub_path[DCP6_NAME_LEN * 2 + 16];
    u32 len = 0;
    int pages = 0;

    dcp6_nub_path(nub_path, sizeof(nub_path), name);
    int nub = adt_path_offset(adt, nub_path);
    const struct adt_segment_ranges *seg =
        nub < 0 ? NULL : adt_getprop(adt, nub, "segment-ranges", &len);
    if (!seg || !len || len % sizeof(*seg) || len > 16 * sizeof(*seg)) {
        dlog("%s: no segment-ranges on %s: its firmware memory is not known\n", what, nub_path);
        (*missed)++;
        return 0;
    }
    for (u32 i = 0; i < len / sizeof(*seg); i++) {
        struct adt_segment_ranges r;
        memcpy(&r, &seg[i], sizeof(r));
        if (!r.size)
            continue;
        if (r.size > DCP6_SEG_MAX_SIZE || r.phys > UINT64_MAX - DCP6_SEG_MAX_SIZE - SZ_16K) {
            (*missed)++; /* not a firmware segment's size or address */
            continue;
        }
        pages += dcpext_keep_range(dt, r.phys, r.size, what, "firmware page", "dcpext-firmware",
                                   false, missed);
    }
    return pages;
}

/*
 * Keep the memory of the external processor at ADT /arm-io child `child`, which is not handed
 * over, from the OS. Unless it and its pipe provably do not run
 * (dcpext_not_running()), it may still run, and its DARTs keep translating through their tables,
 * whatever the OS does: each of its firmware segments and the table pages of every DART it and its
 * pipe use (dcpext_keep_darts()) are reserved no-map where they are in the OS's RAM and nothing
 * holds them yet, each on its own. The DARTs are read only if it is powered as iBoot leaves a
 * running processor (dcpext_powered()); otherwise its tables cannot be known. Nothing about the
 * processor is published, so the kernel does not adopt it. Returns how many references could not
 * be followed or kept: 0 if all of its memory in the OS's RAM is kept.
 */
DCPEXT_XTEXT static int dcpext_keep(void *dt, int child)
{
    const char *name = adt_get_name(adt, child);
    struct dcpext_tables *t = &dcpext_kept.tables;
    char what[DCP6_NAME_LEN + 8];
    u64 darts[DCPEXT_REFS_MAX];
    int missed = 0, tables = 0;

    if (!name) {
        dlog("an ADT processor without a name: its memory is not known\n");
        return 1;
    }
    snprintf(what, sizeof(what), "%s memory", name);
    if (dcpext_not_running(name)) {
        dlog("%s: not running, its pipe neither (its power domains are off): nothing to keep\n",
             what);
        return 0;
    }
    int ndarts = dcpext_keep_darts(child, darts, what, &missed);
    t->n = 0;
    if (ndarts && dcpext_powered(name, what)) {
        dlog("%s: may run but is not powered as a running one: its %d DART(s) not read\n", what,
             ndarts);
        missed += ndarts;
    } else {
        for (int i = 0; i < ndarts; i++)
            dcpext_keep_dart(darts[i], t, what, &missed);
    }
    int fw = dcpext_keep_segments(dt, name, what, &missed);
    for (int i = 0; i < t->n; i++)
        tables += dcpext_keep_range(dt, t->page[i], SZ_16K, what, "DART table page",
                                    "dcpext-tables", true, &missed);
    dlog("%s: not handed over, may run: %d firmware and %d DART table page(s) (of %d DART(s)) "
         "reserved in the OS's RAM, %d reference(s) not followed or kept\n",
         what, fw, tables, ndarts, missed);
    return missed;
}
#endif /* ESP_STAGE2 */

/* Whether the processor at `coproc` (its reg[0]) is handed over */
DCPEXT_XTEXT static bool dcpext_is_handed(u64 coproc)
{
    for (int i = 0; i < dcpext_kept.nhanded; i++)
        if (dcpext_kept.handed[i] == coproc)
            return true;
    return false;
}

/*
 * Withdraw from each device tree processor of a known block (dcpext_blocks[]) that is not handed
 * over what the input tree promised of it, by which the kernel would adopt it: the ready marker of
 * the firmware-ready path (older firmware), its image, firmware version and compatibility, the
 * firmware clock ids, and memory-region entries past those memory-region-names names (the ones
 * the firmware-ready path appends). The reservations they point at stay. One handed over loses
 * only the ready marker, which firmware given its clocks never gets. With none of these the
 * kernel leaves the processor and its DARTs as iBoot left them. Returns -1 if the tree cannot be
 * edited.
 */
DCPEXT_XTEXT static int dcpext_withdraw(void *dt)
{
    static const char props[][36] = {
        "apple,t8132-dcpext-firmware-ready",
        "apple,firmware-uuid",
        "apple,firmware-version",
        "apple,firmware-compat",
        "apple,clock-ids",
    };

    for (size_t b = 0; b < ARRAY_SIZE(dcpext_blocks); b++) {
        int node = -1;
        while ((node = fdt_node_offset_by_compatible(dt, node, dcpext_blocks[b].dcpext)) >= 0) {
            int len, named = fdt_stringlist_count(dt, node, "memory-region-names");
            const fdt32_t *mr = fdt_getprop(dt, node, "memory-region", &len);
            u64 coproc;
            bool handed = !dcpext_dt_reg(dt, node, &coproc) && dcpext_is_handed(coproc);
            if (!handed && mr && named >= 0 && len > named * (int)sizeof(*mr)) {
                fdt32_t keep[8];
                if (named > (int)ARRAY_SIZE(keep))
                    return -1;
                memcpy(keep, mr, named * sizeof(*mr));
                if (fdt_setprop(dt, node, "memory-region", keep, named * sizeof(*mr)))
                    return -1;
            }
            for (size_t i = 0; i < (handed ? 1 : ARRAY_SIZE(props)); i++) {
                int ret = fdt_delprop(dt, node, props[i]);
                if (ret && ret != -FDT_ERR_NOTFOUND)
                    return -1;
            }
        }
        if (node != -FDT_ERR_NOTFOUND)
            return -1;
    }
    return 0;
}

#ifdef ESP_STAGE2
/*
 * kboot.c's T8132 route on firmware the OS gives its clocks, in the ESP Stage 2, after the handoff
 * (dt_set_dcpext_handoff()): withdraw what the input tree promised of every
 * processor not handed over (dcpext_withdraw()), and keep the memory of every external processor
 * the ADT describes (an /arm-io child of device_type dcp other than the internal /arm-io/dcp) that
 * is not handed over (dcpext_keep()), whatever the device tree says of it or why it was not handed
 * over. Returns 0 if each such processor provably does not run or all of its memory in the OS's
 * RAM is kept, -1 (each reason logged) if not, or if the withdrawal failed: the OS must then not be
 * started, as it could reuse memory a processor or its pipe still uses.
 */
DCPEXT_ENTRY int dt_keep_dcpext(void *dt)
{
    int io = adt_path_offset(adt, "/arm-io"), internal = adt_path_offset(adt, "/arm-io/dcp");
    int child = io, missed = 0;

    dcp6.soc = &dcp_soc_dcpext;
    if (dcpext_withdraw(dt)) {
        dlog("what the device tree promised of the external processors cannot be withdrawn\n");
        missed++;
    }
    if (io < 0) {
        dlog("no ADT /arm-io: the external processors cannot be found\n");
        return -1;
    }
    ADT_FOREACH_CHILD(adt, child)
    {
        u64 addr;
        if (child == internal || !dcpext_adt_is(child, "device_type", "dcp") ||
            (!dcpext_adt_reg(child, &addr) && dcpext_is_handed(addr)))
            continue;
        missed += dcpext_keep(dt, child);
    }
    if (missed)
        dlog("%d reference(s) to memory an external processor may still use not kept from the "
             "OS\n",
             missed);
    return missed ? -1 : 0;
}
#else
/*
 * kboot.c's T8132 route on firmware the OS gives its clocks, in a Stage 1, which has no room to
 * hand the external processors over or to keep their memory: withdraw what the input tree
 * promised of each (dcpext_withdraw()), and boot only if every external processor the ADT
 * describes provably does not run, nor its pipe (dcpext_not_running()). One that may still run
 * uses its firmware segments and DART tables as iBoot left them, and only the ESP Stage 2 finds
 * and keeps those (dcpext_keep()). Returns -1 (each reason logged) if one may run or the
 * withdrawal failed: the OS must then not be started.
 */
DCPEXT_ENTRY int dt_keep_dcpext(void *dt)
{
    int io = adt_path_offset(adt, "/arm-io"), internal = adt_path_offset(adt, "/arm-io/dcp");
    int child = io, running = 0;

    dcp6.soc = &dcp_soc_dcpext;
    if (dcpext_withdraw(dt)) {
        dlog("what the device tree promised of the external processors cannot be withdrawn\n");
        return -1;
    }
    if (io < 0) {
        dlog("no ADT /arm-io: the external processors cannot be found\n");
        return -1;
    }
    ADT_FOREACH_CHILD(adt, child)
    {
        const char *name;
        if (child == internal || !dcpext_adt_is(child, "device_type", "dcp"))
            continue;
        name = adt_get_name(adt, child);
        if (!name || !dcpext_not_running(name)) {
            dlog("%s: may still run, and a Stage 1 cannot keep its memory from the OS (boot "
                 "through the ESP Stage 2)\n",
                 name ? name : "an ADT processor without a name");
            running++;
        }
    }
    return running ? -1 : 0;
}
#endif /* ESP_STAGE2 */

#ifdef ESP_STAGE2

/*
 * ESP Stage 2 only (kboot.h): the handoff of the external processors. Stage 1 has no room for it.
 * A Stage 1 normally chainloads the ESP Stage 2, which hands them over; one that starts an OS
 * itself keeps kboot.c's firmware-ready path for older firmware, and on firmware given its clocks
 * keeps their memory without handing them over (dt_keep_dcpext()).
 */

/* One external processor, as matched between the device tree and the ADT */
struct dcpext {
    char dt_path[DCP6_NAME_LEN * 2];
    char name[DCP6_NAME_LEN]; /* its ADT node's (dcpext0), or the DT path until matched */
    const char *display;      /* its block's display subsystem compatible */
    int adt;                  /* /arm-io/<name> */
    u32 sid;                  /* its firmware DART stream */
    u64 coproc, dart, vm_base, vm_size;
    struct dcp6_clocks clk; /* its pipe's */
};

/* Per-call state of dt_set_dcpext_handoff() */
static struct {
    bool headless;        /* no panel: no internal handoff, the external processors only */
    const char *uuid;     /* the image the internal DCP's nub runs, which each must run */
    struct dcp6_seg text; /* the internal nub's __TEXT, which each must share */
    int n;
    struct dcpext ext[DCPEXT_MAX];
    struct dcpext_tables tables;      /* scratch for one processor's DARTs */
    struct dcpext_tables disp_tables; /* with no panel: the display subsystem DART's */
} dcpext_run;

/*
 * The DART window of stream `sid`: the DART has that stream (sid-count) and gives vm-base and
 * vm-size-<sid> (or vm-size when it has no per-stream size).
 */
DCPEXT_XTEXT static int dcpext_adt_window(int dart, u32 sid, u64 *vm_base, u64 *vm_size)
{
    char prop[24];
    u32 count;

    snprintf(prop, sizeof(prop), "vm-size-%u", sid);
    if (dcp6_adt_u32(dart, "sid-count", &count) || sid >= count ||
        dcp6_adt_u64(dart, "vm-base", vm_base) ||
        (dcp6_adt_u64(dart, prop, vm_size) && dcp6_adt_u64(dart, "vm-size", vm_size)))
        return -1;
    /* One 36-bit DVA window in its alias form (the low 36 bits of the base are the DVA) */
    return !*vm_size || (*vm_base & DART_DVA_MASK) || (*vm_size & (SZ_16K - 1)) ||
                   *vm_size > DART_DVA_MASK + 1
               ? -1
               : 0;
}

/*
 * The processor's ADT node: the one /arm-io child of device_type dcp at its device tree reg[0],
 * and the ADT's description of its firmware DART stream (iommu-parent), which the device tree's
 * iommus and DART must match: the same stream, the DART at the ADT DART's address, and an
 * apple,dma-range equal to the ADT window of that stream.
 */
DCPEXT_XTEXT static int dcpext_match(void *dt, struct dcpext *x)
{
    int node = fdt_path_offset(dt, x->dt_path), io = adt_path_offset(adt, "/arm-io"), len;
    int child = io, n = 0;
    u64 addr;

    if (node < 0 || io < 0 || dcpext_dt_reg(dt, node, &x->coproc))
        bail("%s: no reg\n", x->name);
    ADT_FOREACH_CHILD(adt, child)
    {
        if (!dcpext_adt_is(child, "device_type", "dcp") || dcpext_adt_reg(child, &addr) ||
            addr != x->coproc)
            continue;
        x->adt = child;
        n++;
    }
    if (n != 1)
        bail("%s: %d ADT processors at 0x%lx\n", x->name, n, x->coproc);
    snprintf(x->name, sizeof(x->name), "%s", adt_get_name(adt, x->adt));

    u32 ph;
    int dart_adt = dcp6_adt_u32(x->adt, "iommu-parent", &ph) ? -1 : dcpext_adt_stream(ph, &x->sid);
    if (dart_adt < 0 || dcpext_adt_reg(dart_adt, &x->dart) ||
        dcpext_adt_window(dart_adt, x->sid, &x->vm_base, &x->vm_size))
        bail("%s: the ADT does not describe its DART stream\n", x->name);

    const fdt32_t *iommus = fdt_getprop(dt, node, "iommus", &len);
    if (!iommus || len != 2 * (int)sizeof(fdt32_t) || fdt32_ld(&iommus[1]) != x->sid)
        bail("%s: iommus is not <&dart %u>, the ADT's stream\n", x->name, x->sid);
    int dart = fdt_node_offset_by_phandle(dt, fdt32_ld(&iommus[0]));
    if (dart < 0 || fdt_node_check_compatible(dt, dart, "apple,t8110-dart") ||
        dcpext_dt_reg(dt, dart, &addr) || addr != x->dart)
        bail("%s: its DART is not the ADT's apple,t8110-dart at 0x%lx\n", x->name, x->dart);
    const fdt32_t *range = fdt_getprop(dt, dart, "apple,dma-range", &len);
    if (!range || len != 4 * (int)sizeof(fdt32_t) ||
        (((u64)fdt32_ld(&range[0]) << 32) | fdt32_ld(&range[1])) != x->vm_base ||
        (((u64)fdt32_ld(&range[2]) << 32) | fdt32_ld(&range[3])) != x->vm_size)
        bail("%s: DART apple,dma-range is not the ADT window <0x%lx 0x%lx>\n", x->name, x->vm_base,
             x->vm_size);
    char what[sizeof(x->name) + 8];
    snprintf(what, sizeof(what), "%s DART", x->name);
    if (dcpext_run.headless &&
        (dcp6_status_disabled(dt, node, x->name) || dcp6_status_disabled(dt, dart, what)))
        return -1;
    return 0;
}

/*
 * A DART stream as iBoot leaves a running device's: the DART's TTBR/TCR protection set (the
 * kernel then keeps its tables instead of resetting it), and the stream translating, not
 * bypassed, through a valid root. Only read, guarded, and only once the DART's power is checked.
 */
DCPEXT_XTEXT static int dcpext_stream_locked(u64 dart, u32 sid, const char *what)
{
    if (sid >= DART_STREAMS_MAX)
        bail("%s: stream %u is not a DART stream\n", what, sid);
    int guard = dcp6_guard_begin();
    u32 prot = read32(dart + DART_T8110_PROTECT);
    u32 tcr = read32(dart + DART_T8110_TCR(sid));
    u32 ttbr = read32(dart + DART_T8110_TTBR(sid));
    if (dcp6_guard_end(guard))
        bail("%s: reading DART 0x%lx faulted\n", what, dart);
    if (!(prot & DART_T8110_PROTECT_TTBR_TCR))
        bail("%s: DART 0x%lx is not locked (PROTECT 0x%x)\n", what, dart, prot);
    if (!(tcr & DART_T8110_TCR_TRANSLATE) || (tcr & DART_T8110_TCR_BYPASS_DART) ||
        !(ttbr & DART_T8110_TTBR_VALID))
        bail("%s: DART 0x%lx stream %u is not translating through a root (TCR 0x%x, TTBR 0x%x)\n",
             what, dart, sid, tcr, ttbr);
    return 0;
}

/* Why dcpext_dart_tables() refused, printed once its guarded reads are known not to have faulted */
static char dcpext_why[192];
#define refuse(...)                                                                                \
    do {                                                                                           \
        snprintf(dcpext_why, sizeof(dcpext_why), __VA_ARGS__);                                     \
        return -1;                                                                                 \
    } while (0)

DCPEXT_XTEXT static int dcpext_table_add(struct dcpext_tables *t, u64 page, const char *what,
                                         u64 dart)
{
    int missed = 0;

    /* In DRAM (checked by the caller); a memory-controller carveout is not DART table memory */
    if (!dcpext_keep_page(t, page, 0, UINT64_MAX, &missed))
        refuse("%s: DART 0x%lx table page 0x%lx is in a memory carveout, or past %d pages to "
               "keep\n",
               what, dart, page, DCPEXT_TABLES_MAX);
    return 0;
}

DCPEXT_XTEXT static int dcpext_dart_tables_inner(u64 dart, const char *what,
                                                 struct dcpext_tables *t, u64 dram_base,
                                                 u64 dram_size)
{
    u32 protect = read32(dart + DART_T8110_PROTECT);
    u32 sids = FIELD_GET(DART_T8110_PARAMS4_NUM_SIDS, read32(dart + DART_T8110_PARAMS4));
    bool locked = protect & DART_T8110_PROTECT_TTBR_TCR;
    int before = t->n, live = 0;

    if (!sids || sids > DART_T8110_STREAMS_REG_MAX)
        refuse("%s: DART 0x%lx reports %u streams\n", what, dart, sids);
    for (u32 sid = 0; sid < sids; sid++) {
        if (!(read32(dart + DART_T8110_ENABLE_STREAMS + 4 * (sid / 32)) & BIT(sid % 32)))
            continue; /* traffic on a disabled stream is dropped: its TCR/TTBR are leftovers */
        u32 tcr = read32(dart + DART_T8110_TCR(sid));
        u32 ttbr = read32(dart + DART_T8110_TTBR(sid));
        if (!locked) {
            /* The kernel resets an unlocked DART: only an idle one is safe to hand it */
            if (tcr & (DART_T8110_TCR_TRANSLATE | DART_T8110_TCR_BYPASS_DART |
                       DART_T8110_TCR_BYPASS_DAPF | DART_T8110_TCR_REMAP_EN))
                refuse("%s: DART 0x%lx is not locked (PROTECT 0x%x) and stream %u is live "
                       "(TCR 0x%x)\n",
                       what, dart, protect, sid, tcr);
            continue;
        }
        if (!tcr)
            continue;
        if (!(tcr & DART_T8110_TCR_TRANSLATE) ||
            (tcr &
             (DART_T8110_TCR_BYPASS_DART | DART_T8110_TCR_REMAP_EN | DART_T8110_TCR_FOUR_LEVEL)) ||
            !(ttbr & DART_T8110_TTBR_VALID))
            refuse("%s: DART 0x%lx stream %u is not a two-level translation (TCR 0x%x, TTBR "
                   "0x%x)\n",
                   what, dart, sid, tcr, ttbr);
        u64 l1 = (u64)FIELD_GET(DART_T8110_TTBR_ADDR, ttbr) << DART_T8110_TTBR_SHIFT;
        if (!dcpext_table_in_dram(l1, dram_base, dram_size))
            refuse("%s: DART 0x%lx stream %u root 0x%lx is not in DRAM\n", what, dart, sid, l1);
        if (dcpext_table_add(t, l1, what, dart))
            return -1;
        for (u64 i = 0; i < DART_ENTRIES; i++) {
            u64 e1 = read64(l1 + 8 * i);
            if (!(e1 & DART_PTE_VALID))
                continue;
            u64 l2 = (e1 & DART_PTE_ADDR) << DART_PTE_SHIFT;
            if (!dcpext_table_in_dram(l2, dram_base, dram_size) || l2 == l1)
                refuse("%s: DART 0x%lx stream %u L2 table 0x%lx is not in DRAM\n", what, dart, sid,
                       l2);
            if (dcpext_table_add(t, l2, what, dart))
                return -1;
        }
        live++;
    }
    snprintf(dcpext_why, sizeof(dcpext_why),
             "%s: DART 0x%lx %s, %d translating stream(s), %d table page(s)\n", what, dart,
             locked ? "locked" : "unlocked and idle", live, t->n - before);
    return 0;
}

/*
 * The tables of a DART that iBoot may have left running, before the processor behind it is
 * promised to the kernel. Unlocked, the kernel reprograms it: every enabled stream must be idle,
 * and there is nothing to keep. Locked, the kernel keeps its tables: every enabled stream that is
 * set up must translate through two-level tables in DRAM, whose pages (root and L2) are added to
 * `t` for a reservation. Anything else refuses. Only read, guarded.
 */
DCPEXT_XTEXT static int dcpext_dart_tables(u64 dart, const char *what, struct dcpext_tables *t)
{
    u64 dram_base, dram_size;
    if (dcp6_dram(&dram_base, &dram_size))
        return -1;
    dcpext_why[0] = 0;
    int guard = dcp6_guard_begin();
    int ret = dcpext_dart_tables_inner(dart, what, t, dram_base, dram_size);
    if (dcp6_guard_end(guard))
        bail("%s: reading DART 0x%lx or its tables faulted\n", what, dart);
    dlog("%s", dcpext_why); /* the refusal, or what was found */
    return ret;
}

#undef refuse

/*
 * Keep the table pages in `t` from the OS (dcpext_keep_range()): a page in the RAM the OS gets that
 * no reservation holds yet is reserved (no-map, named by its address); one outside that RAM is not
 * the OS's. -1 (logged) at the first one that cannot be kept.
 */
DCPEXT_XTEXT static int dcpext_reserve_tables(void *dt, const struct dcpext_tables *t,
                                              const char *what)
{
    int missed = 0;

    for (int i = 0; !missed && i < t->n; i++)
        dcpext_keep_range(dt, t->page[i], SZ_16K, what, "DART table page", "dcpext-tables", true,
                          &missed);
    return missed ? -1 : 0;
}

/*
 * Whether every stream the device tree node at `node` and its children use is one the ADT gives the
 * processor or its pipe (refs[], n of them): each iommus must be a list of (DART, stream) pairs on
 * apple,t8110-dart DARTs that take one cell, each at the address of an ADT DART with that stream.
 * With `piodma`, the node must have a piodma child with one stream, its pipe's. Nothing is read
 * from a register: this is checked before any DART is. -1 (logged) if not, or if the description
 * cannot be read whole.
 */
DCPEXT_XTEXT static int dcpext_node_check(void *dt, int node, const char *what,
                                          const struct dcpext_ref *refs, int n, bool piodma)
{
    int depth = 0, dev = node, pio = 0;
    if (node < 0)
        bail("%s: no device tree node\n", what);
    do {
        int len = 0;
        const char *name = fdt_get_name(dt, dev, NULL);
        const fdt32_t *iommus = fdt_getprop(dt, dev, "iommus", &len);
        bool is_pio = depth == 1 && name && !strcmp(name, "piodma");
        if (iommus && (len <= 0 || len % (2 * (int)sizeof(*iommus))))
            bail("%s: %s iommus is not a list of (DART, stream) pairs\n", what, name);
        for (int i = 0; iommus && i + 1 < len / (int)sizeof(*iommus); i += 2) {
            int dart = fdt_node_offset_by_phandle(dt, fdt32_ld(&iommus[i])), clen = 0, k;
            const fdt32_t *cells = dart < 0 ? NULL : fdt_getprop(dt, dart, "#iommu-cells", &clen);
            u32 sid = fdt32_ld(&iommus[i + 1]);
            u64 base;
            if (dart < 0 || fdt_node_check_compatible(dt, dart, "apple,t8110-dart") || !cells ||
                clen != sizeof(*cells) || fdt32_ld(cells) != 1 || dcpext_dt_reg(dt, dart, &base))
                bail("%s: %s iommus[%d] is not a one-cell apple,t8110-dart\n", what, name, i / 2);
            for (k = 0;
                 k < n && (refs[k].dart != base || refs[k].sid != sid || (is_pio && !refs[k].pipe));
                 k++)
                ;
            if (k == n)
                bail("%s: %s stream %u on DART 0x%lx is not one the ADT gives it%s\n", what, name,
                     sid, base, is_pio ? "s pipe" : " or its pipe");
            pio += is_pio;
        }
        dev = fdt_next_node(dt, dev, &depth);
    } while (dev >= 0 && depth > 0);
    if (dev < 0 && dev != -FDT_ERR_NOTFOUND)
        bail("%s: the device tree cannot be walked\n", what);
    if (piodma && pio != 1)
        bail("%s: no piodma child with one stream\n", what);
    return 0;
}

/* The tables of each DART of refs[] (n of them), into `t`: dcpext_dart_tables() */
DCPEXT_XTEXT static int dcpext_ref_tables(const struct dcpext_ref *refs, int n, const char *what,
                                          struct dcpext_tables *t)
{
    u64 darts[DCPEXT_REFS_MAX];
    int nd = dcpext_ref_darts(refs, n, darts);

    t->n = 0;
    for (int i = 0; i < nd; i++)
        if (dcpext_dart_tables(darts[i], what, t))
            return -1;
    return 0;
}

/*
 * With no panel, the display subsystem (alias disp0) is enabled with its DART, which the internal
 * DCP iBoot started and parked still uses: only if each stream disp0 and its children use is one
 * the ADT gives the internal DCP's display subsystem (dcpext_adt_pipe(), dcpext_node_check()), the
 * internal DCP is powered and disp0's scanout stream is locked, so that the kernel keeps its
 * tables and the boot console. The table pages of every stream set up on the ADT display
 * subsystem's DARTs (scanout and piodma) are collected, to be reserved when the subsystem is
 * enabled. Only read, guarded, and no DART before those checks.
 */
DCPEXT_XTEXT static int dcpext_display_locked(void *dt)
{
    const char *path = fdt_get_alias(dt, "disp0"), *what = "the display subsystem";
    int disp = path ? fdt_path_offset(dt, path) : -1, len, n = 0, missed = 0;
    int dcp = adt_path_offset(adt, "/arm-io/dcp");
    const fdt32_t *iommus = disp < 0 ? NULL : fdt_getprop(dt, disp, "iommus", &len);
    int dart = !iommus || len != 2 * (int)sizeof(fdt32_t)
                   ? -1
                   : fdt_node_offset_by_phandle(dt, fdt32_ld(&iommus[0]));
    struct dcpext_ref refs[DCPEXT_REFS_MAX];
    u64 base;

    if (dart < 0 || dcpext_dt_reg(dt, dart, &base) || dcp < 0)
        bail("the display subsystem has no DART\n");
    int pipe = dcpext_adt_pipe(dcp, "display-subsystem", "dcp");
    if (pipe < 0)
        return -1;
    dcpext_adt_refs(pipe, refs, &n, true, what, &missed);
    if (missed || dcpext_node_check(dt, disp, what, refs, n, false) ||
        dcpext_powered("dcp", "dcp") || dcpext_stream_locked(base, fdt32_ld(&iommus[1]), what))
        return -1;
    return dcpext_ref_tables(refs, n, what, &dcpext_run.disp_tables);
}

/*
 * Hand one external processor over, into `dt` (a scratch copy): everything is checked against the
 * ADT before the first edit. Returns 0 if published, nonzero (with its reason logged) if not.
 */
DCPEXT_XTEXT static int dcpext_fill(void *dt, struct dcpext *x)
{
    struct dcp6_seg segs[DCPEXT6_SEGS];
    struct dcpext_ref refs[DCPEXT_REFS_MAX];
    u32 ph[3], len = 0;
    int missed = 0, pipe;

    if (dcpext_match(dt, x))
        return -1;
    int node = fdt_path_offset(dt, x->dt_path);

    /*
     * The DARTs it and its pipe use come from the ADT. Each stream the device tree gives it and
     * its piodma must be one of theirs before any DART is read, and they are read only once its
     * power, and its pipe's above it, is checked: their tables to keep, or refused.
     */
    int nrefs = dcpext_adt_supply(x->adt, refs, &pipe, x->name, &missed);
    if (missed || dcpext_node_check(dt, node, x->name, refs, nrefs, true) ||
        dcpext_powered(x->name, x->name) || dcpext_stream_locked(x->dart, x->sid, x->name) ||
        dcpext_ref_tables(refs, nrefs, x->name, &dcpext_run.tables))
        return -1;
    if (dcpext_placeholders(dt, node, x->name, ph))
        return -1;

    char nub_path[DCP6_NAME_LEN * 2 + 16];
    dcp6_nub_path(nub_path, sizeof(nub_path), x->name);
    int nub = adt_path_offset(adt, nub_path);
    const char *uuid = nub < 0 ? NULL : adt_getprop(adt, nub, "uuid", &len);
    if (!dcp6_is_uuid(uuid, len) || strcmp(uuid, dcpext_run.uuid))
        bail("%s: does not run the internal DCP's image %s\n", x->name, dcpext_run.uuid);
    if (dcpext_nub_segs(x->name, nub, x->vm_base, x->vm_size, segs))
        return -1;
    if (segs[SEG_TEXT].phys != dcpext_run.text.phys || segs[SEG_TEXT].size != dcpext_run.text.size)
        bail("%s: __TEXT 0x%lx+0x%lx is not the internal DCP's\n", x->name, segs[SEG_TEXT].phys,
             segs[SEG_TEXT].size);

    /* Its firmware is given its pipe's ADT clock-ids, as the internal DCP's is given disp0's */
    if (fdt_getprop(dt, node, "clocks", NULL) || fdt_getprop(dt, node, "clock-names", NULL) ||
        fdt_getprop(dt, node, "apple,clock-ids", NULL))
        bail("%s: already has clocks\n", x->name);
    char pipe_what[2 * DCP6_NAME_LEN + 4];
    snprintf(pipe_what, sizeof(pipe_what), "%s: %s", x->name, adt_get_name(adt, pipe));
    if (dcp6_read_clocks(pipe, pipe_what, &x->clk))
        return -1;

    /*
     * Beside the internal handoff, __TEXT is its region (kboot.c reserved it as asc-firmware@);
     * with no panel, the first processor reserves it for both. The reservations are checked here,
     * so that only a full device tree fails below.
     */
    char text_name[64];
    const struct dcp6_seg *text = &segs[SEG_TEXT];
    snprintf(text_name, sizeof(text_name),
             dcpext_run.headless ? "dcp-text@%lx" : "asc-firmware@%lx", text->phys);
    int shared = dcp6_find_resv(dt, text_name, text->phys, text->size);
    if (shared == -FDT_ERR_NOTFOUND && dcpext_run.headless) {
        if (dcp6_resv_conflict(dt, text->phys, text->size, text_name))
            return -1;
    } else if (shared < 0 || fdt_node_check_compatible(dt, shared, "apple,asc-mem")) {
        bail("%s: no apple,asc-mem /reserved-memory/%s for the shared __TEXT\n", x->name,
             text_name);
    }
    if (dcp6_resv_conflict(dt, segs[SEG_DATA].phys, segs[SEG_DATA].size, x->name) ||
        dcp6_resv_conflict(dt, segs[SEG_3].phys, segs[SEG_3].size, x->name))
        return -1;
    if (dcpext_reserve_tables(dt, &dcpext_run.tables, x->name))
        return -1;
    if (dcpext_fill_mem(dt, x->dt_path, x->name, segs, ph, text_name, dcpext_run.headless,
                        x->vm_base) ||
        fdt_setprop_string(dt, fdt_path_offset(dt, x->dt_path), "apple,firmware-uuid", uuid) ||
        dcp6_publish_clocks(dt, x->dt_path, x->name, &x->clk))
        bail("%s: no room in the device tree for its handoff\n", x->name);
    return 0;
}

/* The device tree's external processors of a known block, by compatible; returns how many */
DCPEXT_XTEXT static int dcpext_find(void *dt)
{
    dcpext_run.n = 0;
    for (size_t b = 0; b < ARRAY_SIZE(dcpext_blocks); b++) {
        int node = -1;
        while ((node = fdt_node_offset_by_compatible(dt, node, dcpext_blocks[b].dcpext)) >= 0) {
            bool seen = false;
            for (int i = 0; i < dcpext_run.n; i++)
                seen |= fdt_path_offset(dt, dcpext_run.ext[i].dt_path) == node;
            if (seen)
                continue;
            if (dcpext_run.n == DCPEXT_MAX) {
                dlog("more than %d external processors; the rest are not handed over\n",
                     DCPEXT_MAX);
                return dcpext_run.n;
            }
            struct dcpext *x = &dcpext_run.ext[dcpext_run.n];
            if (fdt_get_path(dt, node, x->dt_path, sizeof(x->dt_path)))
                continue;
            strncpy(x->name, x->dt_path, sizeof(x->name) - 1); /* zeroed: terminated */
            x->display = dcpext_blocks[b].display;
            dcpext_run.n++;
        }
    }
    return dcpext_run.n;
}

/*
 * The __OS_LOG buffers of the external processors (and, with no panel, of the internal DCP, which
 * is not handed over) keep being written whatever happens to their handoff: reserve them, as their
 * own transaction.
 */
DCPEXT_XTEXT static void dcpext_reserve_oslogs(void *dt)
{
    int io = adt_path_offset(adt, "/arm-io");

    dcp6.nnubs = 0;
    if (dcpext_run.headless)
        dcp6.nubs[dcp6.nnubs++] = "dcp";
    for (int i = 0; i < dcpext_run.n && dcp6.nnubs < DCP6_NUBS_MAX; i++) {
        int node = fdt_path_offset(dt, dcpext_run.ext[i].dt_path), child = io;
        u64 coproc, addr;
        if (io < 0 || dcpext_dt_reg(dt, node, &coproc))
            continue;
        ADT_FOREACH_CHILD(adt, child)
        {
            if (dcpext_adt_is(child, "device_type", "dcp") && !dcpext_adt_reg(child, &addr) &&
                addr == coproc && dcp6.nnubs < DCP6_NUBS_MAX)
                dcp6.nubs[dcp6.nnubs++] = adt_get_name(adt, child);
        }
    }
    dcp6_reserve_oslogs(dt);
}

/*
 * Hand the external processors over (dt_set_dcpext_handoff(), firmware given its clocks). Each
 * processor handed over is recorded in dcpext_kept.handed[]; every way out says why in one line.
 */
DCPEXT_XTEXT static void dcpext_hand_over(void *dt, enum dcp_internal internal)
{
    u32 len = 0, seg_len = 0, names_len = 0;
    int nub = adt_path_offset(adt, DCP6_NUB);
    const char *uuid = nub < 0 ? NULL : adt_getprop(adt, nub, "uuid", &len);

    dcpext_run.headless = internal == DCP_INTERNAL_NO_PANEL;
    if (!dcpext_find(dt)) {
        dlog("the device tree describes no external processor\n");
        return;
    }
    dcpext_reserve_oslogs(dt);

    if (!dcp6_is_uuid(uuid, len)) {
        dlog("no image uuid on %s: external processors not handed over\n", DCP6_NUB);
        return;
    }
    dcpext_run.uuid = uuid;
    if (internal != DCP_INTERNAL_COMPLETE && internal != DCP_INTERNAL_NO_PANEL) {
        dlog("internal DCP handoff not complete: external processors not handed over\n");
        return;
    }
    if (internal == DCP_INTERNAL_COMPLETE) {
        const char *dcp_path = fdt_get_alias(dt, "dcp");
        int dcp = dcp_path ? fdt_path_offset(dt, dcp_path) : -1, ulen = 0;
        const char *published = dcp < 0 ? NULL : fdt_getprop(dt, dcp, "apple,firmware-uuid", &ulen);
        if (!published || ulen != (int)len || memcmp(published, uuid, len)) {
            dlog("dcp was not handed over with image %s: external processors not handed over\n",
                 uuid);
            return;
        }
        /* The internal handoff gave this image's firmware its clocks: so are the processors'. */
        if (!fdt_getprop(dt, dcp, "apple,clock-ids", NULL)) {
            dlog("dcp was handed over without firmware clocks: external processors not handed "
                 "over\n");
            return;
        }
    }
    const struct adt_segment_ranges *ranges = adt_getprop(adt, nub, "segment-ranges", &seg_len);
    const char *names = adt_getprop(adt, nub, "segment-names", &names_len);
    struct adt_segment_ranges r;
    if (!ranges || seg_len < sizeof(r) || seg_len % sizeof(r) || !names ||
        !dcp6_seg_name_is(names, names_len, SEG_TEXT, "__TEXT")) {
        dlog("the internal DCP's nub has no __TEXT: external processors not handed over\n");
        return;
    }
    memcpy(&r, &ranges[SEG_TEXT], sizeof(r));
    dcpext_run.text = (struct dcp6_seg){r.phys, ALIGN_UP((u64)r.size, SZ_16K), r.remap, r.unk};
    if (r.unk != SEG_FLAGS_TEXT || !r.size || firmware_os_components() == V_UNKNOWN) {
        dlog("no internal __TEXT or OS firmware release to publish: external processors not "
             "handed over\n");
        return;
    }

    if (dcpext_run.headless && dcpext_display_locked(dt)) {
        dlog("no panel, and the display subsystem's DART is not as iBoot leaves it: external "
             "processors not handed over\n");
        return;
    }

    const char *display = NULL;
    for (int i = 0; i < dcpext_run.n; i++) {
        struct dcpext *x = &dcpext_run.ext[i];
        void *scratch = dcp6_scratch(dt);
        if (!scratch)
            return;
        if (dcpext_fill(scratch, x)) {
            free(scratch);
            continue;
        }
        if (!dcp6_commit(dt, scratch)) {
            dlog("%s handed over (image %s, stream %u, %u pipe clocks)\n", x->name, uuid, x->sid,
                 x->clk.n);
            dcpext_kept.handed[dcpext_kept.nhanded++] = x->coproc;
            display = display ?: x->display;
        }
    }
    /*
     * With no panel, a processor committed above keeps its table reservations even if the display
     * subsystem is not enabled below and the processor stays disabled: its DARTs still run as
     * iBoot left them.
     */
    if (!dcpext_run.headless || !display)
        return;
    void *scratch = dcp6_scratch(dt);
    if (!scratch)
        return;
    if (dcpext_reserve_tables(scratch, &dcpext_run.disp_tables, "the display subsystem") ||
        dcp6_headless_display(scratch, display)) {
        dlog("display subsystem not enabled; the external processors stay disabled\n");
        free(scratch);
    } else if (!dcp6_commit(dt, scratch)) {
        dlog("no panel: display subsystem and its DART enabled for the external processors\n");
    }
}

/*
 * kboot.c's M4 handoff, after its internal DCP handoff: hand the external display processors over
 * from this boot's ADT and device tree, with no board, chip or OS release test. The only register
 * accesses are guarded reads of the PMGR power states, the DART state and the page tables of the
 * DARTs the ADT and the device tree point at; table pages in the OS's RAM are reserved.
 *
 * Only for an image whose firmware the OS gives its clocks (`fw_clocks`: kboot.c's firmware-27
 * rule, the one it publishes dcp's clocks by; beside the internal handoff, dcp must carry them);
 * otherwise nothing is done and 0 is returned, and kboot.c keeps the firmware-ready path. That is
 * decided first, from `fw_clocks` alone: a boot of such firmware never gets that path, whatever its
 * ADT lacks. Otherwise 1, whatever was published: the processors of such an image are this
 * function's. Which images the kernel drives is its own decision, by the apple,firmware-uuid
 * published here. Each processor of a known block (dcpext_blocks[]) is matched to its ADT node by
 * address and checked against it (DART stream and window, pipe, image, layout, the shared __TEXT),
 * and is its own transaction: a refusal is one log line and publishes nothing for that processor.
 *
 * Beside a complete internal handoff (DCP_INTERNAL_COMPLETE, which published this image on dcp
 * and reserved its __TEXT) the processors share that __TEXT, and their nodes keep their status:
 * the kernel's display gate admits them. With no panel (DCP_INTERNAL_NO_PANEL) they must be
 * disabled, share the internal nub's __TEXT, reserved here, and once one is published the display
 * subsystem and its DART are enabled for them. After any other internal outcome nothing is handed
 * over: an external processor must never cost the panel.
 *
 * Every processor that is not handed over, for any reason, then has what the input tree promised
 * of it withdrawn, and every one the ADT describes keeps its memory from the OS (dt_keep_dcpext()):
 * it may still run as iBoot left it. If that memory cannot all be kept, -1: the OS must not start.
 */
DCPEXT_ENTRY int dt_set_dcpext_handoff(void *dt, enum dcp_internal internal, bool fw_clocks)
{
    memset(&dcp6, 0, sizeof(dcp6));
    memset(&dcpext_run, 0, sizeof(dcpext_run));
    dcpext_kept.nhanded = 0;
    dcp6.soc = &dcp_soc_dcpext;

    if (!fw_clocks) {
        u32 len = 0;
        int nub = adt_path_offset(adt, DCP6_NUB);
        const char *uuid = nub < 0 ? NULL : adt_getprop(adt, nub, "uuid", &len);
        dlog("image %s is not given its clocks by the OS: external processors left to the "
             "firmware-ready path\n",
             dcp6_is_uuid(uuid, len) ? uuid : "(none)");
        return 0;
    }
    dcpext_hand_over(dt, internal);
    return dt_keep_dcpext(dt) ? -1 : 1;
}
#endif /* ESP_STAGE2 */

/*
 * For an SoC without an opt-in: the device tree has the display block the handoff is for, the dcp
 * and disp0 aliases naming nodes of the SoC's compatibles. Only the presence is checked here;
 * dcp6_check_dt() checks the rest before anything is published.
 */
static bool dcp6_dt_describes(void *dt)
{
    const char *dcp = fdt_get_alias(dt, "dcp");
    const char *disp = fdt_get_alias(dt, "disp0");
    int dcp_node = dcp ? fdt_path_offset(dt, dcp) : -1;
    int disp_node = disp ? fdt_path_offset(dt, disp) : -1;
    return dcp_node >= 0 && disp_node >= 0 &&
           !fdt_node_check_compatible(dt, dcp_node, dcp6.soc->dcp_compat) &&
           !fdt_node_check_compatible(dt, disp_node, dcp6.soc->disp_compat);
}

/* ---- T6050 internal display ---- */

/*
 * iBoot leaves the DCP running and both of its DARTs locked on four-level roots. The kernel adopts
 * that session and resolves firmware DVAs through the live tables, so this publishes no
 * iommu-addresses: only what the ADT says, checked against the device tree and the registers.
 * A row is picked by the image id the nub reports (ADT uuid). A row without dcp_fw gives the DCP
 * nodes the OS firmware's version, so it also pins that OS firmware (27.0 and 27.0.1 report the
 * same iBoot version). A row with dcp_fw names the image's DCP ABI itself and is picked by its
 * image id alone: no other handoff step reads the OS firmware.
 */
#ifdef ESP_STAGE2
/*
 * The DCP image of 27.3 beta 1 takes the 27.3 method table: its nodes get 27.3.0, which the kernel
 * maps to that table, rather than the beta's OS firmware numbers (27.2.98.1). Its row is built
 * into the ESP Stage 2 only: a Stage 1 booting Linux directly keeps the boot framebuffer on it.
 */
static const struct fw_version_info t6050_fw_27_3 = {V27_3B, "27.3", {27, 3, 0}, 3, ""};
#endif

static const struct {
    u32 os_fw; /* the OS firmware the image was measured on; matched only without dcp_fw */
    char uuid[37];
    bool ext; /* also hand off the external display engines running this image */
    /* The firmware version the DCP nodes get, if not the OS firmware's (see t6050_fw_27_3) */
    const struct fw_version_info *dcp_fw;
} t6050_images[] = {
    {V27_0, "64863924-B56B-3E32-87FE-038677F52709", true},
    /* K116s (16" M5 Pro, OLED), 26B8125 */
    {V27_2, "3D6C8857-E6F1-3D2E-9DFF-587028AE0C6E", true},
    /* The same boards on 27.2.1 (26B8132), computed from that restore image */
    {V27_2, "F8CA9020-69FB-3D3B-89CA-FBE1DF7B0753", true},
    /* J775c (Mac Studio M5 Max) on 27.2 (26B123): its own DCP image, measured on that
     * machine; the image id is not shared across T6050 boards, so the rows pair with the
     * image the ADT reports below. The J775D's (M5 Ultra) dcpext engines run it too */
    {V27_2, "C51FB0C8-C45D-39B0-85BC-520E600FC950", true},
    /* 27.2.1 (26B131), which the T6050 boards of the 27.2 restore image also run: its image id,
     * computed from that restore image */
    {V27_2, "F7A23EEA-1630-3E78-BD25-D1EF87595FD5", true},
#ifdef ESP_STAGE2
    /* J714c (14" M5 Max) on 27.3 beta 1 (26C5035, mBoot-20457.60.65.0.1) */
    {V27_3B, "58CB3FFC-B2BA-352E-B20B-71A91B15FA9F", true, &t6050_fw_27_3},
#endif
};
#define T6050_NDISP     5       /* disp0 reg[0..4] are the dcp's disp-0..disp-4 */
#define T6050_BW_BASE   0x20000 /* bandwidth agent 0's scratch in the PMC metadata */
#define T6050_BW_STRIDE 0x4000
#define T6050_CLOCKS    4
#define T6050_MBOX      0x8000 /* the ASC mailbox, from the coprocessor base */
#define T6050_PATH      64
#define T6050_ENGINES   8 /* dcpext0..7 */
#define T6050_STATUS    "aurora,t6050-dcp-handoff"
#define T6050_TCR_WANT  (DART_T8110_TCR_TRANSLATE | DART_T8110_TCR_FOUR_LEVEL)
#define T6050_TCR_MASK  (T6050_TCR_WANT | DART_T8110_TCR_BYPASS_DART)
/* Runs once per boot: size over speed, and out of .text into .rodata.xtext (AURA_XTEXT) */
#ifdef __clang__
#define T6050_MINSIZE __attribute__((minsize))
#else
#define T6050_MINSIZE
#endif
#define T6050_INIT T6050_MINSIZE AURA_XTEXT
#define T6050_TEXT T6050_MINSIZE AURA_XTEXT

/*
 * Nodes, by device tree path; the first five are enabled by the handoff. T6050_PMC: the PMC
 * metadata node a prewired tree's apple,bw-scratch names.
 */
enum {
    T6050_DCP,
    T6050_DISP,
    T6050_MBOXN,
    T6050_DART_DCP,
    T6050_DART_DISP,
    T6050_PIODMA,
    T6050_PMC,
    T6050_N
};

static struct {
    char path[T6050_N][T6050_PATH];
    u64 coproc, pmc, pmc_size, vram, vram_size;
    u32 bw_offset, nits, nclk, clk_id[T6050_CLOCKS], clk_hz[T6050_CLOCKS], pmc_ph;
    const char *gamut;
    const char *uuid; /* the pinned image of the running OS firmware */
    u32 ext_aura;     /* external engines Aura enabled itself (bit n for dcpextN) */
    bool ext;
    const struct fw_version_info *dcp_fw; /* the version the DCP nodes get */
    bool headless;                        /* no panel: t6050_headless_handoff() */
    bool scanout;  /* the headless engine is the one this stage scanned out on */
    bool prewired; /* clocks and bandwidth scratch prewired: t6050_prewired() */
} t6050;

/* The dcp's reg entries and the ADT reg each equals (coproc: a prefix of it) */
static const struct {
    char name[10];
    u8 idx;
    bool disp0;
} t6050_regs[] = {
    {"coproc", 0, false}, {"iop-vbar", 1, false}, {"disp-0", 0, true}, {"disp-1", 1, true},
    {"disp-2", 2, true},  {"disp-3", 3, true},    {"disp-4", 4, true},
};

/* The DART streams: ADT DART, stream, the node that maps through it and the DART's node */
static const struct {
    char adt[20];
    u8 sid, node, dart;
} t6050_streams[] = {
    {"/arm-io/dart-dcp", 23, T6050_DCP, T6050_DART_DCP},
    {"/arm-io/dart-disp0", 0, T6050_DISP, T6050_DART_DISP},
    {"/arm-io/dart-disp0", 16, T6050_PIODMA, T6050_DART_DISP},
};

static T6050_TEXT int t6050_adt_reg(const char *path, int idx, u64 *addr, u64 *size)
{
    int p[8];
    return adt_path_offset_trace(adt, path, p) < 0 ? -1
                                                   : adt_get_reg(adt, p, "reg", idx, addr, size);
}

/* A bandwidth scratch word: non-zero, 32-bit aligned, and inside the PMC metadata */
static bool t6050_bw_valid(u32 bw, u64 meta_size)
{
    return bw && !(bw & 3) && meta_size >= 4 && bw <= meta_size - 4;
}

/* /vram holds the boot framebuffer: whole 16K pages, non-empty, and containing the framebuffer */
static T6050_TEXT int t6050_check_vram(u64 *vram, u64 *vram_size)
{
    u64 fb = cur_boot_args.video.base, fb_size = dcp6_fb_size();
    if (t6050_adt_reg("/vram", 0, vram, vram_size) || !*vram_size ||
        ((*vram | *vram_size) & (SZ_16K - 1)) || !fb || !fb_size || fb < *vram ||
        fb - *vram >= *vram_size || fb_size > *vram + *vram_size - fb)
        return -1;
    return 0;
}

static T6050_TEXT int t6050_setprop(void *dt, int which, const char *prop, const void *val, int len)
{
    int node = kboot_fdt_path_exact(dt, which < 0 ? "/chosen" : t6050.path[which]);
    return node < 0 ? node : fdt_setprop(dt, node, prop, val, len);
}

/* Add `name` under `parent` with a fresh phandle; returns the phandle, 0 on failure */
static T6050_TEXT u32 t6050_add_node(void *dt, const char *parent, const char *name)
{
    u32 ph;
    int p = kboot_fdt_path_exact(dt, parent);
    int node = p < 0 ? p : fdt_add_subnode(dt, p, name);
    if (node < 0 || fdt_generate_phandle(dt, &ph) || fdt_setprop_u32(dt, node, "phandle", ph))
        return 0;
    return ph;
}

/*
 * The unique `compat` node whose coprocessor (first reg) is at `coproc`, or -1 when missing or
 * ambiguous (more than one matching node).
 */
static T6050_TEXT int t6050_node_at(void *dt, const char *compat, u64 coproc)
{
    int match = -1, o = -1;

    while ((o = fdt_node_offset_by_compatible(dt, o, compat)) >= 0) {
        int len;
        const fdt64_t *reg = fdt_getprop(dt, o, "reg", &len);
        if (reg && len >= 16 && fdt64_ld(&reg[0]) == coproc) {
            if (match >= 0)
                return -1;
            match = o;
        }
    }
    return o == -FDT_ERR_NOTFOUND ? match : -1;
}

/*
 * The tree describes its inherited internal display by address, with clocks and bandwidth
 * scratch prewired: its apple,t6050-dcp node at the ADT dcp's coprocessor address already
 * carries clocks, apple,clock-ids and apple,bw-scratch (the J716c's). An aliased tree adds none
 * of them (t6050_check_dt() refuses them there). t6050_check_prewired() checks them against the
 * ADT.
 */
static T6050_TEXT bool t6050_prewired(void *dt)
{
    u64 coproc;
    int dcp = t6050_adt_reg("/arm-io/dcp", 0, &coproc, NULL)
                  ? -1
                  : t6050_node_at(dt, "apple,t6050-dcp", coproc);
    return dcp >= 0 && fdt_getprop(dt, dcp, "clocks", NULL) &&
           fdt_getprop(dt, dcp, "apple,clock-ids", NULL) &&
           fdt_getprop(dt, dcp, "apple,bw-scratch", NULL);
}

/*
 * Picks the row of the image a nub reports: the internal DCP's, or on a board without a panel the
 * engine the display subsystem scans out through. A row whose DCP nodes take the OS firmware's
 * version must also be the running OS firmware's; one with its own dcp_fw is picked by the image
 * alone. False if no row matches.
 */
static T6050_TEXT bool t6050_pick_image(const char *uuid, u32 len)
{
    for (size_t i = 0; i < ARRAY_SIZE(t6050_images); i++)
        if (dcp6_is_uuid(uuid, len) && !strcmp(uuid, t6050_images[i].uuid) &&
            (t6050_images[i].dcp_fw || os_firmware.version == t6050_images[i].os_fw)) {
            t6050.uuid = t6050_images[i].uuid;
            t6050.ext = t6050_images[i].ext;
            t6050.dcp_fw = t6050_images[i].dcp_fw ? t6050_images[i].dcp_fw : &os_firmware;
            return true;
        }
    return false;
}

/*
 * The scratch offset of the PMGR bandwidth requester that `disp`'s bw_req interrupt names (ADT
 * /arm-io/pmgr bwr-agent), or 0; if `die` is non-NULL, *die is that interrupt's die.
 */
static T6050_TEXT u32 t6050_bw_agent(const char *disp, u32 *die)
{
    u32 len = 0, val = 0, fn[3];
    int node = adt_path_offset(adt, disp), pmgr = adt_path_offset(adt, "/arm-io/pmgr");
    const u8 *agents = pmgr < 0 ? NULL : adt_getprop(adt, pmgr, "bwr-agent", &len);
    if (!agents || node < 0 || dcp6_adt_u32(pmgr, "AAPL,phandle", &val) ||
        adt_getprop_copy(adt, node, "function-bw_req_interrupt0", fn, sizeof(fn)) != sizeof(fn) ||
        fn[0] != val)
        return 0;
    for (u32 off = 0; off + 24 <= len; off += 24) {
        u32 birq;
        memcpy(&birq, agents + off + 4, sizeof(birq));
        if (agents[off] == 1 && birq == fn[2]) {
            if (die)
                *die = birq >> 28;
            return T6050_BW_BASE + agents[off + 2] * T6050_BW_STRIDE;
        }
    }
    return 0;
}

/* The ADT side: firmware, VRAM and segments, bandwidth scratch, clocks, panel */
static T6050_INIT int t6050_check_adt(void)
{
    u32 len = 0, val = 0;
    int nub = adt_path_offset(adt, DCP6_NUB);
    int disp0 = adt_path_offset(adt, "/arm-io/disp0");
    const char *uuid = nub < 0 ? NULL : adt_getprop(adt, nub, "uuid", &len);

    if (!t6050_pick_image(uuid, len))
        bail("OS firmware %s with DCP image %s is not a known pair\n", os_firmware.string,
             dcp6_is_uuid(uuid, len) ? uuid : "(none)");
    if (dcp6_adt_u32(nub, "running", &val) || val != 1 || disp0 < 0 ||
        adt_getprop(adt, disp0, "external", NULL))
        bail("the DCP is not running an internal panel\n");

    /* /vram holds the boot framebuffer; it and the firmware stay out of the OS's RAM */
    u64 ram = cur_boot_args.phys_base, ram_size = cur_boot_args.mem_size;
    const struct adt_segment_ranges *seg = adt_getprop(adt, nub, "segment-ranges", &len);
    bool vram_seg = false;
    if (t6050_check_vram(&t6050.vram, &t6050.vram_size) || !seg || !len || len % sizeof(*seg) ||
        len > 16 * sizeof(*seg))
        bail("no /vram holding the boot framebuffer, or bad segment-ranges\n");
    for (u32 i = 0; i < len / sizeof(*seg); i++) {
        struct adt_segment_ranges r;
        memcpy(&r, &seg[i], sizeof(r));
        u64 size = ALIGN_UP((u64)r.size, SZ_16K);
        vram_seg |= r.phys == t6050.vram && size == t6050.vram_size;
        /* __OS_LOG is reserved by dcp6_reserve_oslogs() */
        if (r.unk != SEG_FLAGS_OSLOG && dcp6_overlaps(r.phys, size, ram, ram_size))
            bail("DCP segment %u (0x%lx) lies in the OS's RAM\n", i, r.phys);
    }
    if (!vram_seg)
        bail("/vram is not a DCP segment\n");

    /* The scratch of the PMGR bandwidth requester disp0's bw_req interrupt names */
    if (t6050_adt_reg("/arm-io/dcp", 0, &t6050.coproc, NULL) ||
        t6050_adt_reg("/arm-io/disp0", 4, &t6050.pmc, &t6050.pmc_size) || t6050.pmc_size < 4)
        bail("no dcp registers or PMC metadata\n");
    t6050.bw_offset = t6050_bw_agent("/arm-io/disp0", NULL);
    if (!t6050_bw_valid(t6050.bw_offset, t6050.pmc_size))
        bail("no bandwidth scratch for disp0\n");

    /* The firmware's clocks: clock-ids index /arm-io clock-frequencies from 256 */
    int arm = adt_path_offset(adt, "/arm-io");
    u32 flen = 0;
    const u32 *ids = adt_getprop(adt, disp0, "clock-ids", &len);
    const u32 *freq = arm < 0 ? NULL : adt_getprop(adt, arm, "clock-frequencies", &flen);
    t6050.nclk = ids ? len / 4 : 0;
    if (!t6050.nclk || len % 4 || t6050.nclk > T6050_CLOCKS || !freq)
        bail("no disp0 clock-ids or clock-frequencies\n");
    for (u32 i = 0; i < t6050.nclk; i++) {
        u32 idx = ids[i] - 256;
        if (ids[i] < 256 || idx >= flen / 4 || !freq[idx])
            bail("no frequency for clock %u\n", ids[i]);
        t6050.clk_id[i] = ids[i];
        t6050.clk_hz[i] = freq[idx];
    }

    /* The panel's brightness scale, in nits (16.16) */
    t6050.nits = dcp6_adt_max_nits();
    if (!t6050.nits)
        bail("no panel user-accessible-max-nits\n");

    int product = adt_path_offset(adt, "/product");
    t6050.gamut = product < 0 ? NULL : adt_getprop(adt, product, "artwork-display-gamut", &len);
    if (t6050.gamut && (!len || len > 16 || t6050.gamut[len - 1]))
        t6050.gamut = NULL;
    return 0;
}

/* Whether `node` is available as Linux reads status: absent, or first string "okay" or "ok" */
static T6050_TEXT bool t6050_available(void *dt, int node)
{
    int len;
    const char *status = node < 0 ? NULL : fdt_getprop(dt, node, "status", &len);
    if (!status)
        return node >= 0 && len == -FDT_ERR_NOTFOUND;
    size_t slen = strnlen(status, len);
    if (slen == (size_t)len)
        return false;
    return (slen == 4 && !memcmp(status, "okay", 4)) || (slen == 2 && !memcmp(status, "ok", 2));
}

/*
 * Every reg window of `node` reaches the CPU at its own address. Its parent, each bus above it
 * and the root have 2 address and 2 size cells. Each bus has an empty ranges, or one with no
 * wrapping entry whose first entry holding the window's start (the one an OS translates through)
 * maps it to the same address and holds the window whole.
 */
static T6050_INIT bool t6050_identity_reg(void *dt, int node)
{
    int len, rlen, parent = fdt_parent_offset(dt, node);
    const fdt64_t *reg = fdt_getprop(dt, node, "reg", &len);

    if (!reg || !len || len % 16 || parent < 0 || fdt_address_cells(dt, parent) != 2 ||
        fdt_size_cells(dt, parent) != 2)
        return false;
    for (int bus = parent; bus > 0; bus = fdt_parent_offset(dt, bus)) {
        int up = fdt_parent_offset(dt, bus);
        const fdt32_t *r = fdt_getprop(dt, bus, "ranges", &rlen);
        if (up < 0 || fdt_address_cells(dt, bus) != 2 || fdt_size_cells(dt, bus) != 2 || !r ||
            fdt_address_cells(dt, up) != 2 || fdt_size_cells(dt, up) != 2 || rlen % 24)
            return false;
        for (int i = 0; i < rlen / 4; i += 6) {
            u64 child = (u64)fdt32_ld(&r[i]) << 32 | fdt32_ld(&r[i + 1]);
            u64 from = (u64)fdt32_ld(&r[i + 2]) << 32 | fdt32_ld(&r[i + 3]);
            u64 size = (u64)fdt32_ld(&r[i + 4]) << 32 | fdt32_ld(&r[i + 5]);
            if (child > UINT64_MAX - size || from > UINT64_MAX - size)
                return false;
        }
        for (int w = 0; rlen && w < len / 16; w++) {
            u64 a = fdt64_ld(&reg[2 * w]), sz = fdt64_ld(&reg[2 * w + 1]);
            int i = 0;
            u64 child = 0, from = 0, size = 0;
            for (; i < rlen / 4; i += 6) {
                child = (u64)fdt32_ld(&r[i]) << 32 | fdt32_ld(&r[i + 1]);
                from = (u64)fdt32_ld(&r[i + 2]) << 32 | fdt32_ld(&r[i + 3]);
                size = (u64)fdt32_ld(&r[i + 4]) << 32 | fdt32_ld(&r[i + 5]);
                if (a >= child && a - child < size)
                    break;
            }
            if (i >= rlen / 4 || child != from || sz > size || a - child > size - sz)
                return false;
        }
    }
    return true;
}

/*
 * A prewired tree's clocks and bandwidth scratch, against the ADT: apple,clock-ids are disp0's
 * clock-ids in order, each of clocks is a distinct available fixed clock, and apple,bw-scratch is
 * <&pmc 0 T6050_NDISP offset> for disp0's bandwidth agent, in a node whose reg is disp0's PMC
 * metadata. t6050_publish() sets the clocks' rates and enables that node.
 */
static T6050_INIT int t6050_check_prewired(void *dt, int dcp)
{
    int len, clen;
    const fdt32_t *ids = fdt_getprop(dt, dcp, "apple,clock-ids", &len);
    const fdt32_t *clk = fdt_getprop(dt, dcp, "clocks", &clen);

    if (!ids || !clk || len != (int)t6050.nclk * 4 || clen != len)
        bail("dcp clocks and apple,clock-ids are not disp0's %u clock(s)\n", t6050.nclk);
    for (u32 i = 0; i < t6050.nclk; i++) {
        int c = fdt_node_offset_by_phandle(dt, fdt32_ld(&clk[i])), ncells = 0;
        const fdt32_t *cells = c < 0 ? NULL : fdt_getprop(dt, c, "#clock-cells", &ncells);
        bool dup = false;
        for (u32 j = 0; j < i; j++)
            dup |= fdt32_ld(&clk[j]) == fdt32_ld(&clk[i]);
        /* One cell per clock: each a distinct fixed clock that takes no arguments */
        if (fdt32_ld(&ids[i]) != t6050.clk_id[i] || c < 0 ||
            fdt_node_check_compatible(dt, c, "fixed-clock") || !cells || ncells != 4 ||
            fdt32_ld(cells) || dup || !t6050_available(dt, c))
            bail("dcp clock %u is not its own available fixed clock for disp0 clock %u\n", i,
                 t6050.clk_id[i]);
    }

    const fdt32_t *s = fdt_getprop(dt, dcp, "apple,bw-scratch", &len);
    int pmc = s && len == 16 ? fdt_node_offset_by_phandle(dt, fdt32_ld(&s[0])) : -1;
    clen = 0;
    const fdt32_t *pcells = pmc < 0 ? NULL : fdt_getprop(dt, pmc, "#apple,bw-scratch-cells", &clen);
    const fdt64_t *reg = pmc < 0 ? NULL : fdt_getprop(dt, pmc, "reg", &len);
    if (!pcells || clen != 4 || fdt32_ld(pcells) != 3 || !t6050_identity_reg(dt, pmc) || !reg ||
        len != 16 || fdt64_ld(&reg[0]) != t6050.pmc || fdt64_ld(&reg[1]) != t6050.pmc_size ||
        fdt32_ld(&s[1]) || fdt32_ld(&s[2]) != T6050_NDISP || fdt32_ld(&s[3]) != t6050.bw_offset ||
        fdt_get_path(dt, pmc, t6050.path[T6050_PMC], T6050_PATH))
        bail("dcp apple,bw-scratch is not offset 0x%x of the PMC metadata at 0x%lx\n",
             t6050.bw_offset, t6050.pmc);
    t6050.pmc_ph = fdt32_ld(&s[0]);
    return 0;
}

/*
 * The display subsystem: disp0 in an aliased tree, and in a prewired one the only node of its
 * compatible. A tree with more than one (one per die) does not say which one the dcp feeds.
 */
static T6050_INIT int t6050_disp_node(void *dt)
{
    if (!t6050.prewired)
        return kboot_fdt_path_exact(dt, "disp0");
    int disp = fdt_node_offset_by_compatible(dt, -1, dcp6.soc->disp_compat);
    if (disp >= 0 && fdt_node_offset_by_compatible(dt, disp, dcp6.soc->disp_compat) >= 0)
        bail("more than one display subsystem: no prewired handoff\n");
    return disp;
}

/*
 * The device tree side: the nodes it describes match the ADT, and nothing is published yet. An
 * aliased tree names dcp and disp0 by alias; a prewired one has its dcp at the ADT's coprocessor
 * address and one display subsystem.
 */
static T6050_INIT int t6050_check_dt(void *dt)
{
    char (*path)[T6050_PATH] = t6050.path;
    int dcp = t6050.prewired ? t6050_node_at(dt, dcp6.soc->dcp_compat, t6050.coproc)
                             : kboot_fdt_path_exact(dt, "dcp");
    int disp = t6050_disp_node(dt);
    int parent = dcp < 0 ? dcp : fdt_parent_offset(dt, dcp);
    int len = -1;

    if (dcp < 0 || disp < 0 || fdt_node_check_compatible(dt, dcp, dcp6.soc->dcp_compat) ||
        fdt_node_check_compatible(dt, disp, dcp6.soc->disp_compat) ||
        fdt_get_path(dt, dcp, path[T6050_DCP], T6050_PATH) ||
        fdt_get_path(dt, disp, path[T6050_DISP], T6050_PATH))
        bail("no dcp and display subsystem nodes of apple,t6050-dcp and apple,display-subsystem\n");
    if (parent < 0 || dcp6_cells_2_2(dt, dcp, "dcp") || !t6050_identity_reg(dt, dcp) ||
        fdt_subnode_offset(dt, dcp, "panel") < 0)
        bail("dcp is not on an identity-mapped bus, or has no panel child\n");
    if (dcp6_status_disabled(dt, dcp, "dcp") || dcp6_status_disabled(dt, disp, "disp0"))
        return -1;
    if (fdt_getprop(dt, dcp, "memory-region", NULL) || fdt_getprop(dt, disp, "memory-region", NULL))
        bail("the device tree already has a memory-region\n");
    if (t6050.prewired) {
        if (t6050_check_prewired(dt, dcp))
            return -1;
    } else if (fdt_getprop(dt, dcp, "clocks", NULL) ||
               fdt_getprop(dt, dcp, "apple,bw-scratch", NULL)) {
        bail("the device tree already has clocks or apple,bw-scratch\n");
    }

    for (size_t i = 0; i < ARRAY_SIZE(t6050_regs); i++) {
        u64 a, s;
        int idx = fdt_stringlist_search(dt, dcp, "reg-names", t6050_regs[i].name);
        const fdt64_t *reg = fdt_getprop(dt, dcp, "reg", &len);
        if (idx < 0 || !reg || len < (idx + 1) * 16 ||
            t6050_adt_reg(t6050_regs[i].disp0 ? "/arm-io/disp0" : "/arm-io/dcp", t6050_regs[i].idx,
                          &a, &s) ||
            fdt64_ld(&reg[2 * idx]) != a || fdt64_ld(&reg[2 * idx + 1]) > s ||
            (i && fdt64_ld(&reg[2 * idx + 1]) != s))
            bail("dcp %s differs from the ADT\n", t6050_regs[i].name);
    }

    const fdt32_t *mboxes = fdt_getprop(dt, dcp, "mboxes", &len);
    int mbox = mboxes && len == 4 ? fdt_node_offset_by_phandle(dt, fdt32_ld(mboxes)) : -1;
    const fdt64_t *reg = mbox < 0 ? NULL : fdt_getprop(dt, mbox, "reg", &len);
    if (!reg || len < 16 || fdt64_ld(&reg[0]) != t6050.coproc + T6050_MBOX ||
        fdt_node_check_compatible(dt, mbox, "apple,asc-mailbox-v4") ||
        dcp6_status_disabled(dt, mbox, "the dcp mailbox") ||
        fdt_get_path(dt, mbox, path[T6050_MBOXN], T6050_PATH))
        bail("dcp mboxes is not the ASC mailbox at 0x%lx\n", t6050.coproc + T6050_MBOX);
    snprintf(path[T6050_PIODMA], T6050_PATH, "%s/piodma", path[T6050_DCP]);
    return 0;
}

/*
 * An engine's memory stays out of the OS's RAM [phys_base, +mem_size): every segment of the nub at
 * `nub_path` but __OS_LOG (dcp6_reserve_oslogs() reserves those) and, for each of the `nstreams`
 * streams (ADT DART darts[i], stream sids[i]), its ADT page-table region pt-region-<sid>, which
 * must be page-aligned and hold the stream's l1-tt root page.
 */
static T6050_TEXT int t6050_check_placement(const char *nub_path, const char *const *darts,
                                            const u8 *sids, int nstreams)
{
    u64 ram = cur_boot_args.phys_base, ram_size = cur_boot_args.mem_size;
    u32 len = 0;
    int nub = adt_path_offset(adt, nub_path);
    const struct adt_segment_ranges *seg =
        nub < 0 ? NULL : adt_getprop(adt, nub, "segment-ranges", &len);

    if (!seg || !len || len % sizeof(*seg) || len > 16 * sizeof(*seg))
        bail("%s: no or bad segment-ranges\n", nub_path);
    for (u32 i = 0; i < len / sizeof(*seg); i++) {
        struct adt_segment_ranges r;
        memcpy(&r, &seg[i], sizeof(r));
        u64 size = ALIGN_UP((u64)r.size, SZ_16K);
        if (r.unk != SEG_FLAGS_OSLOG && dcp6_overlaps(r.phys, size, ram, ram_size))
            bail("%s: segment %u (0x%lx) lies in the OS's RAM\n", nub_path, i, r.phys);
    }

    for (int i = 0; i < nstreams; i++) {
        char name[16];
        u64 lo, hi, l1, count;
        int node = adt_path_offset(adt, darts[i]);
        snprintf(name, sizeof(name), "l1-tt-%u", sids[i]);
        if (node < 0 || dcp6_adt_u64_pair(node, name, &l1, &count) || !l1)
            bail("%s: no %s\n", darts[i], name);
        snprintf(name, sizeof(name), "pt-region-%u", sids[i]);
        if (dcp6_adt_u64_pair(node, name, &lo, &hi) || hi <= lo ||
            ((lo | hi | l1) & (DART_PAGE - 1)) || l1 < lo || l1 > hi - DART_PAGE ||
            dcp6_overlaps(lo, hi - lo, ram, ram_size))
            bail("%s: %s is missing, does not hold l1-tt-%u or lies in the OS's RAM\n", darts[i],
                 name, sids[i]);
    }
    return 0;
}

/*
 * External engine `n` is live in hardware: its power words (and its DARTs' domains) are active,
 * its ASC CPU is running, and both DART streams (SID 23 on dart-dcpextN, SID 16 on dart-dispextN)
 * are locked in four-level translate mode on the ADT's l1-tt roots.
 */
static T6050_TEXT int t6050_check_ext_live(int n, u64 coproc, const u64 base[2])
{
    char a[24];
    u64 ps[12];
    u32 pval[12];

    snprintf(a, sizeof(a), "/arm-io/dcpext%d", n);
    int nps = pmgr_adt_collect_psregs(a, ps, NULL, ARRAY_SIZE(ps));
    if (nps <= 0)
        bail("dcpext%d: no power words\n", n);
    int before = dcp6_guard_begin();
    for (int i = 0; i < nps; i++)
        pval[i] = read32(ps[i]);
    if (dcp6_guard_end(before))
        bail("dcpext%d: reading power words faulted\n", n);
    for (int i = 0; i < nps; i++)
        if (!dcp6_ps_on(pval[i]))
            bail("dcpext%d: not powered: 0x%lx = 0x%x\n", n, ps[i], pval[i]);

    before = dcp6_guard_begin();
    u32 bad = read32(coproc + ASC_CPU_CONTROL) & ASC_CPU_CONTROL_RUN ? 0 : BIT(2);
    for (int i = 0; i < 2; i++) {
        u32 sid = i ? 16 : 23;
        char d[32], t[16];
        u64 l1, cnt;
        snprintf(d, sizeof(d), i ? "/arm-io/dart-dispext%d" : "/arm-io/dart-dcpext%d", n);
        snprintf(t, sizeof(t), "l1-tt-%u", sid);
        if (dcp6_adt_u64_pair(adt_path_offset(adt, d), t, &l1, &cnt) || !l1) {
            bad |= BIT(i);
            continue;
        }
        u32 tcr = read32(base[i] + DART_T8110_TCR(sid)),
            ttbr = read32(base[i] + DART_T8110_TTBR(sid));
        if (!(read32(base[i] + DART_T8110_PROTECT) & DART_T8110_PROTECT_TTBR_TCR) ||
            (tcr & T6050_TCR_MASK) != T6050_TCR_WANT || !(ttbr & DART_T8110_TTBR_VALID) ||
            ((u64)FIELD_GET(DART_T8110_TTBR_ADDR, ttbr) << DART_T8110_TTBR_SHIFT) != l1)
            bad |= BIT(i);
    }
    if (dcp6_guard_end(before) || bad)
        bail("dcpext%d: not live (mask 0x%x: bit 2 stopped, 0-1 a stream not locked)\n", n, bad);
    return 0;
}

/*
 * External engine `n` in the ADT and hardware: its nub must report running == 1 and a valid UUID
 * (matching the pinned image when one has been selected), its firmware segments and both DART
 * page-table regions (dart-dcpextN SID 23, dart-dispextN SID 16) must lie outside the OS's RAM,
 * and it must be powered and locked on those ADT roots.
 */
static T6050_TEXT int t6050_check_ext_adt(int n)
{
    char nub_path[64], eng_path[24], dd[2][32];
    const char *darts[2] = {dd[0], dd[1]};
    static const u8 sids[2] = {23, 16};
    u64 coproc, base[2];
    u32 len = 0, val = 0;

    if (n < 0 || n >= T6050_ENGINES)
        return -1;
    snprintf(nub_path, sizeof(nub_path), "/arm-io/dcpext%d/iop-dcpext%d-nub", n, n);
    int nub = adt_path_offset(adt, nub_path);
    const char *uuid = nub < 0 ? NULL : adt_getprop(adt, nub, "uuid", &len);
    if (!dcp6_is_uuid(uuid, len) || (t6050.uuid && strcmp(uuid, t6050.uuid)) ||
        dcp6_adt_u32(nub, "running", &val) || val != 1)
        bail("dcpext%d: not running the pinned image\n", n);
    snprintf(eng_path, sizeof(eng_path), "/arm-io/dcpext%d", n);
    snprintf(dd[0], sizeof(dd[0]), "/arm-io/dart-dcpext%d", n);
    snprintf(dd[1], sizeof(dd[1]), "/arm-io/dart-dispext%d", n);
    if (t6050_check_placement(nub_path, darts, sids, 2))
        return -1;
    if (t6050_adt_reg(eng_path, 0, &coproc, NULL) || t6050_adt_reg(dd[0], 0, &base[0], NULL) ||
        t6050_adt_reg(dd[1], 0, &base[1], NULL))
        bail("dcpext%d: no ADT reg\n", n);
    return t6050_check_ext_live(n, coproc, base);
}

/*
 * Whether phandle `ph` is the display DART of an available apple,t6050-dcpext engine matching ADT
 * dcpextN (`*eng`): an available t8110 DART with one iommu cell at the ADT's dart-dispextN, that
 * the engine's piodma child maps through as SID 16. Neither internal DART is one.
 */
static T6050_TEXT bool t6050_ext_dart_engine(void *dt, u32 ph, int *eng)
{
    int dart = fdt_node_offset_by_phandle(dt, ph), clen = 0, rlen = 0;
    const fdt32_t *cells = dart < 0 ? NULL : fdt_getprop(dt, dart, "#iommu-cells", &clen);
    const fdt64_t *reg = dart < 0 ? NULL : fdt_getprop(dt, dart, "reg", &rlen);
    u64 base, adt_base, coproc;
    char a[32];

    /* The addresses compared below are the CPU's: each node's reg maps 1:1 */
    if (!cells || clen != 4 || fdt32_ld(cells) != 1 || !reg || rlen < 16 ||
        fdt_node_check_compatible(dt, dart, "apple,t8110-dart") || !t6050_available(dt, dart) ||
        !t6050_identity_reg(dt, dart))
        return false;
    base = fdt64_ld(&reg[0]);
    if ((!t6050_adt_reg("/arm-io/dart-dcp", 0, &adt_base, NULL) && adt_base == base) ||
        (!t6050_adt_reg("/arm-io/dart-disp0", 0, &adt_base, NULL) && adt_base == base))
        return false;
    for (int n = 0; n < T6050_ENGINES; n++) { /* dcpext0..7 */
        snprintf(a, sizeof(a), "/arm-io/dart-dispext%d", n);
        if (t6050_adt_reg(a, 0, &adt_base, NULL) || adt_base != base)
            continue;
        snprintf(a, sizeof(a), "/arm-io/dcpext%d", n);
        int ext = t6050_adt_reg(a, 0, &coproc, NULL)
                      ? -1
                      : t6050_node_at(dt, "apple,t6050-dcpext", coproc);
        int pio = ext < 0 ? -1 : fdt_subnode_offset(dt, ext, "piodma"), plen = 0;
        const fdt32_t *p = pio < 0 ? NULL : fdt_getprop(dt, pio, "iommus", &plen);
        if (!t6050_available(dt, ext) || !t6050_identity_reg(dt, ext) || !p || plen != 8 ||
            fdt32_ld(&p[0]) != ph || fdt32_ld(&p[1]) != 16)
            return false;
        if (eng)
            *eng = n;
        return true;
    }
    return false;
}

/*
 * Whether phandle `ph` is the display DART of an apple,t6050-dcpext engine the tree enables whose
 * ADT image and placement checks pass.
 */
static T6050_TEXT bool t6050_ext_display_dart(void *dt, u32 ph)
{
    int n;
    return t6050_ext_dart_engine(dt, ph, &n) && !t6050_check_ext_adt(n);
}

/*
 * A prewired display subsystem's iommus after its first entry: each <&dart 0> an enabled
 * external engine's display DART (t6050_ext_dart_engine()), each once. Engines whose ADT image or
 * placement check fails are dropped from the published scanout list and disabled.
 */
static T6050_TEXT int t6050_check_ext_scanout(void *dt, const fdt32_t *io, int len)
{
    for (int i = 2; i < len / 4; i += 2) {
        for (int j = 2; j < i; j += 2)
            if (fdt32_ld(&io[j]) == fdt32_ld(&io[i]))
                bail("the display subsystem lists one external display DART twice\n");
        if (fdt32_ld(&io[i + 1]) || fdt32_ld(&io[i]) == fdt32_ld(&io[0]) ||
            !t6050_ext_dart_engine(dt, fdt32_ld(&io[i]), NULL))
            bail("display subsystem iommus entry %d is not an enabled external engine's display "
                 "DART\n",
                 i / 2);
    }
    return 0;
}

/* Each stream's iommus against its ADT DART, then, with the display powered, the live state */
static T6050_TEXT int t6050_check_darts(void *dt)
{
    u64 base[3], l1[3], vm_base, vm_size, count;
    char name[16];

    for (int i = 0; i < 3; i++) {
        int node = adt_path_offset(adt, t6050_streams[i].adt);
        snprintf(name, sizeof(name), "l1-tt-%u", t6050_streams[i].sid);
        if (node < 0 || t6050_adt_reg(t6050_streams[i].adt, 0, &base[i], NULL) ||
            dcp6_adt_u64(node, "vm-base", &vm_base) || dcp6_adt_u64(node, "vm-size", &vm_size) ||
            dcp6_adt_u64_pair(node, name, &l1[i], &count) || !l1[i])
            bail("%s: no reg, DVA window or %s\n", t6050_streams[i].adt, name);
        const char *user = t6050.path[t6050_streams[i].node];
        int at = kboot_fdt_path_exact(dt, user), len = 0;
        const fdt32_t *io = at < 0 ? NULL : fdt_getprop(dt, at, "iommus", &len);
        /*
         * The display subsystem's first entry is the internal scanout stream. A prewired tree
         * lists after it the display DARTs of the external engines it enables itself.
         */
        if (t6050.prewired && t6050_streams[i].node == T6050_DISP && len > 8 && !(len % 8)) {
            if (t6050_check_ext_scanout(dt, io, len))
                return -1;
            len = 8;
        }
        int dart =
            dcp6_check_iommus(dt, io, len, user, t6050_streams[i].sid, base[i], vm_base, vm_size);
        if (dart < 0 || fdt_get_path(dt, dart, t6050.path[t6050_streams[i].dart], T6050_PATH))
            return -1;

        /*
         * A prewired tree's handoff reserves no page tables: the stream's ADT table region must
         * be page-aligned, hold its whole root page and lie outside the OS's RAM.
         */
        u64 lo, hi;
        snprintf(name, sizeof(name), "pt-region-%u", t6050_streams[i].sid);
        if (t6050.prewired &&
            (dcp6_adt_u64_pair(node, name, &lo, &hi) || hi <= lo ||
             ((lo | hi | l1[i]) & (DART_PAGE - 1)) || l1[i] < lo || l1[i] > hi - DART_PAGE ||
             dcp6_overlaps(lo, hi - lo, cur_boot_args.phys_base, cur_boot_args.mem_size)))
            bail("%s: %s is missing, does not hold l1-tt-%u or lies in the OS's RAM\n",
                 t6050_streams[i].adt, name, t6050_streams[i].sid);
    }

    if (pmgr_adt_is_powered("/arm-io/dcp") != 1 || pmgr_adt_is_powered("/arm-io/disp0") != 1)
        bail("the display is not powered\n");
    int before = dcp6_guard_begin();
    u32 bad = read32(t6050.coproc + ASC_CPU_CONTROL) & ASC_CPU_CONTROL_RUN ? 0 : BIT(3);
    for (int i = 0; i < 3; i++) {
        u32 sid = t6050_streams[i].sid;
        u32 tcr = read32(base[i] + DART_T8110_TCR(sid)),
            ttbr = read32(base[i] + DART_T8110_TTBR(sid));
        if (!(read32(base[i] + DART_T8110_PROTECT) & DART_T8110_PROTECT_TTBR_TCR) ||
            (tcr & T6050_TCR_MASK) != T6050_TCR_WANT || !(ttbr & DART_T8110_TTBR_VALID) ||
            ((u64)FIELD_GET(DART_T8110_TTBR_ADDR, ttbr) << DART_T8110_TTBR_SHIFT) != l1[i])
            bad |= BIT(i);
    }
    if (dcp6_guard_end(before))
        bail("reading the DCP or its DARTs faulted\n");
    if (bad)
        bail("not live: mask 0x%x (bit 3: DCP stopped; 0-2: dcp, scanout, PIODMA stream not "
             "locked on the ADT's four-level root)\n",
             bad);
    return 0;
}

/* The bandwidth scratch and the firmware clocks, which an aliased tree does not describe */
static T6050_TEXT int t6050_publish_wiring(void *dt)
{
    char name[40], node[T6050_PATH + 40], names[T6050_CLOCKS * 12];
    fdt32_t cells[T6050_CLOCKS], ids[T6050_CLOCKS], v[4];
    int nlen = 0;

    /* The bandwidth scratch, in the PMC metadata (disp0 reg[4]), as register window 5 */
    strcpy(node, t6050.path[T6050_DCP]);
    *strrchr(node, '/') = 0;
    snprintf(name, sizeof(name), "pmc-metadata@%lx", t6050.pmc);
    u32 ph = t6050_add_node(dt, node[0] ? node : "/", name);
    t6050.pmc_ph = ph;
    snprintf(node + strlen(node), sizeof(node) - strlen(node), "/%s", name);
    fdt64_t reg[2] = {cpu_to_fdt64(t6050.pmc), cpu_to_fdt64(t6050.pmc_size)};
    v[0] = cpu_to_fdt32(ph);
    v[1] = cpu_to_fdt32(0);
    v[2] = cpu_to_fdt32(T6050_NDISP);
    v[3] = cpu_to_fdt32(t6050.bw_offset);
    if (!ph || fdt_setprop(dt, kboot_fdt_path_exact(dt, node), "reg", reg, sizeof(reg)) ||
        fdt_setprop_u32(dt, kboot_fdt_path_exact(dt, node), "#apple,bw-scratch-cells", 3) ||
        t6050_setprop(dt, T6050_DCP, "apple,bw-scratch", v, sizeof(v)))
        return -1;

    /* The firmware's clocks, by index into apple,clock-ids */
    for (u32 i = 0; i < t6050.nclk; i++) {
        snprintf(name, sizeof(name), "clock-dcp-firmware-%u", t6050.clk_id[i]);
        snprintf(node, sizeof(node), "/%s", name);
        cells[i] = cpu_to_fdt32(t6050_add_node(dt, "/", name));
        ids[i] = cpu_to_fdt32(t6050.clk_id[i]);
        nlen += snprintf(names + nlen, sizeof(names) - nlen, "firmware-%u", i) + 1;
        if (!cells[i] ||
            fdt_setprop_string(dt, kboot_fdt_path_exact(dt, node), "compatible", "fixed-clock") ||
            fdt_setprop_u32(dt, kboot_fdt_path_exact(dt, node), "#clock-cells", 0) ||
            fdt_setprop_u32(dt, kboot_fdt_path_exact(dt, node), "clock-frequency", t6050.clk_hz[i]))
            return -1;
    }
    if (t6050_setprop(dt, T6050_DCP, "clocks", cells, t6050.nclk * 4) ||
        t6050_setprop(dt, T6050_DCP, "clock-names", names, nlen) ||
        t6050_setprop(dt, T6050_DCP, "apple,clock-ids", ids, t6050.nclk * 4))
        return -1;

    return 0;
}

/*
 * A prewired tree names both (t6050_check_prewired() checked them): the clocks get their rates
 * from the ADT, the PMC metadata node is enabled, and any external engine failing ADT image or
 * placement checks is left out of the display subsystem's scanout iommus.
 */
static T6050_TEXT int t6050_publish_prewired(void *dt)
{
    fdt32_t clk[T6050_CLOCKS];
    int len;
    const fdt32_t *c =
        fdt_getprop(dt, kboot_fdt_path_exact(dt, t6050.path[T6050_DCP]), "clocks", &len);

    if (!c || len != (int)t6050.nclk * 4)
        return -1;
    memcpy(clk, c, len);
    for (u32 i = 0; i < t6050.nclk; i++) {
        int node = fdt_node_offset_by_phandle(dt, fdt32_ld(&clk[i]));
        if (node < 0 || fdt_setprop_u32(dt, node, "clock-frequency", t6050.clk_hz[i]))
            return -1;
    }
    int disp = kboot_fdt_path_exact(dt, t6050.path[T6050_DISP]);
    fdt32_t *io = disp < 0 ? NULL : fdt_getprop_w(dt, disp, "iommus", &len);
    if (io && len > 8 && !(len % 8)) {
        int nkept = 2;
        for (int i = 2; i < len / 4; i += 2) {
            if (!t6050_ext_display_dart(dt, fdt32_ld(&io[i])))
                continue;
            if (nkept != i)
                memmove(&io[nkept], &io[i], 2 * sizeof(io[0]));
            nkept += 2;
        }
        void *prop_data;
        if (nkept < len / 4 &&
            fdt_setprop_placeholder(dt, disp, "iommus", nkept * (int)sizeof(io[0]), &prop_data))
            return -1;
    }
    return t6050_setprop(dt, T6050_PMC, "status", "okay", sizeof("okay"));
}

/* Write the whole handoff into `dt` (a scratch copy) */
static T6050_TEXT int t6050_publish(void *dt)
{
    char name[40], node[T6050_PATH + 40];
    fdt32_t v[1];

    if (firmware_set_fdt(dt, kboot_fdt_path_exact(dt, t6050.path[T6050_DCP]),
                         "apple,firmware-version", t6050.dcp_fw) ||
        firmware_set_fdt(dt, kboot_fdt_path_exact(dt, t6050.path[T6050_DCP]),
                         "apple,firmware-compat", t6050.dcp_fw) ||
        t6050_setprop(dt, T6050_DCP, "apple,firmware-uuid", t6050.uuid, strlen(t6050.uuid) + 1) ||
        (t6050.prewired ? t6050_publish_prewired(dt) : t6050_publish_wiring(dt)))
        return -1;

    /* /vram: the firmware's default framebuffer and the DRM aperture */
    snprintf(name, sizeof(name), "framebuffer@%lx", t6050.vram);
    v[0] = cpu_to_fdt32(dcp6_add_resv(dt, name, t6050.vram, t6050.vram_size, "framebuffer"));
    for (int i = T6050_DCP; i <= T6050_DISP; i++)
        if (!v[0] || t6050_setprop(dt, i, "memory-region", v, 4) ||
            t6050_setprop(dt, i, "memory-region-names", "framebuffer", sizeof("framebuffer")))
            return -1;

    /* The panel: the OS reads its dimensions from the ADT, its brightness scale from here */
    snprintf(node, sizeof(node), "%s/panel", t6050.path[T6050_DCP]);
    int panel = kboot_fdt_path_exact(dt, node);
    if (panel < 0 || (!fdt_getprop(dt, panel, "apple,max-brightness", NULL) &&
                      fdt_setprop_u32(dt, panel, "apple,max-brightness", t6050.nits)))
        return -1;
    if (t6050.gamut && t6050_setprop(dt, T6050_DCP, "apple,artwork-display-gamut", t6050.gamut,
                                     strlen(t6050.gamut) + 1))
        return -1;

    for (int i = T6050_DCP; i < T6050_PIODMA; i++)
        if (t6050_setprop(dt, i, "status", "okay", sizeof("okay")))
            return -1;
    return t6050_setprop(dt, -1, T6050_STATUS, "published", sizeof("published"));
}

/*
 * Headless, the device tree keeps what an engine's output needs disabled until that engine is
 * handed off. A Type-C route (typec-routes): the PHYs (phys) with their mailboxes and the
 * crossbars (mux-controls), each with its power domains, and the HPM each route's endpoint leads
 * to, with the bus it sits on. A fixed route (the HDMI port: die 1's dcpext4, or J716s
 * dcpext1): the PHY with its power domains, the crossbar if the engine names one, and the GPIO
 * controllers of the converter's hotplug input and power enables.
 * The walk finds the first of them still disabled, or with `all` checks the whole route.
 * `fixed` walks only the fixed route of a hybrid engine (J714s dcpext0: the HDMI port beside
 * typec-routes), whose PHY and crossbar output come first, named dp-phy and dp-xbar.
 */
enum { T6050_ROUTE_DONE = DCP_TYPEC_ROUTE_DONE, T6050_ROUTE_BAD = DCP_TYPEC_ROUTE_BAD };

/*
 * The first entry of `prop`, if `names` starts with `name` and the entry holds its provider's
 * `cells` arguments; with neither property, done
 */
static T6050_TEXT int t6050_route_first(void *dt, int node, const char *prop, const char *names,
                                        const char *name, const char *cells, bool all)
{
    int vlen, nlen;
    const fdt32_t *v = fdt_getprop(dt, node, prop, &vlen);
    const char *n = fdt_getprop(dt, node, names, &nlen);

    if (!v && !n)
        return T6050_ROUTE_DONE;
    /* One without the other, named otherwise or cut short: no target, which the walk refuses */
    int target = -1;
    if (v && n && vlen >= 4 && strnlen(n, nlen) < (size_t)nlen && !strcmp(n, name)) {
        target = fdt_node_offset_by_phandle(dt, fdt32_ld(v));
        int clen;
        const fdt32_t *c = target < 0 ? NULL : fdt_getprop(dt, target, cells, &clen);
        if (!c || clen != 4 || fdt32_ld(c) > (u32)(vlen / 4 - 1))
            target = -1;
    }
    return dcp_typec_route_node(dt, target, 0, all);
}

static T6050_TEXT int t6050_route_next(void *dt, int node, bool all, bool fixed)
{
    static const char *const gpios[] = {"hdmi-hpd-gpios", "hdmi-pwren-gpios",
                                        "dp2hdmi-pwren-gpios"};
    int len, r = T6050_ROUTE_DONE, ep = fixed ? -1 : fdt_subnode_offset(dt, node, "typec-routes");
    const fdt32_t *phys = fdt_getprop(dt, node, "phys", &len);

    if (!phys)
        return T6050_ROUTE_DONE;
    r = fixed ? t6050_route_first(dt, node, "phys", "phy-names", "dp-phy", "#phy-cells", all)
              : dcp_typec_route_refs(dt, node, "phys", "#phy-cells", 0, all);
    for (size_t i = 0; ep < 0 && r == T6050_ROUTE_DONE && i < ARRAY_SIZE(gpios); i++)
        r = dcp_typec_route_refs(dt, node, gpios[i], "#gpio-cells", 0, all);
    if (r == T6050_ROUTE_DONE)
        r = fixed ? t6050_route_first(dt, node, "mux-controls", "mux-control-names", "dp-xbar",
                                      "#mux-control-cells", all)
                  : dcp_typec_route_refs(dt, node, "mux-controls", "#mux-control-cells", 0, all);
    if (ep < 0 || r != T6050_ROUTE_DONE)
        return r;
    for (int i = 0; r == T6050_ROUTE_DONE && i < len / 4; i++) {
        int phy = fdt_node_offset_by_phandle(dt, fdt32_ld(&phys[i]));
        const fdt32_t *n = phy < 0 ? NULL : fdt_getprop(dt, phy, "#phy-cells", NULL);
        r = phy < 0 ? T6050_ROUTE_BAD
                    : dcp_typec_route_refs(dt, phy, "mboxes", "#mbox-cells", 0, all);
        i += n ? fdt32_ld(n) : 0;
    }
    if (r != T6050_ROUTE_DONE)
        return r;

    /* Every route's PD controller, and the bus it sits on */
    int rt, routes = 0;
    fdt_for_each_subnode(rt, dt, ep)
    {
        const char *status = fdt_getprop(dt, rt, "status", NULL);
        if (status && strcmp(status, "okay") && strcmp(status, "ok"))
            continue;
        int e = fdt_subnode_offset(dt, rt, "port");
        e = e < 0 ? e : fdt_subnode_offset(dt, e, "endpoint");
        const fdt32_t *remote = e < 0 ? NULL : fdt_getprop(dt, e, "remote-endpoint", NULL);
        int rnode = remote ? fdt_node_offset_by_phandle(dt, fdt32_ld(remote)) : -1;
        int hpm = dcp_typec_route_controller(dt, rnode);
        if (hpm < 0)
            return T6050_ROUTE_BAD;
        r = dcp_typec_route_node(dt, hpm, 0, all);
        if (r == T6050_ROUTE_DONE)
            r = dcp_typec_route_node(dt, fdt_parent_offset(dt, hpm), 0, all);
        if (r != T6050_ROUTE_DONE)
            return r;
        routes++;
    }
    return routes ? T6050_ROUTE_DONE : T6050_ROUTE_BAD;
}

/*
 * Enable an engine's routes, node by node (each write moves the offsets); routes not fully
 * described are left disabled. Each step enables one disabled node, so the tree's node count
 * bounds the walk.
 */
static T6050_TEXT int t6050_route(void *dt, const char *path, int n, bool fixed)
{
    int count = 0, nodes = 0, r = t6050_route_next(dt, kboot_fdt_path_exact(dt, path), true, fixed);
    if (r == T6050_ROUTE_BAD) {
        dlog("dcpext%d: its route is not fully described: handed off without it\n", n);
        return 0;
    }
    for (int o = fdt_next_node(dt, -1, NULL); o >= 0; o = fdt_next_node(dt, o, NULL))
        nodes++;
    while ((r = t6050_route_next(dt, kboot_fdt_path_exact(dt, path), false, fixed)) >= 0 &&
           count < nodes) {
        if (fdt_setprop_string(dt, r, "status", "okay"))
            return -1;
        count++;
    }
    if (r != T6050_ROUTE_DONE)
        return -1;
    if (count)
        dlog("dcpext%d: %d route node(s) enabled\n", n, count);
    return 0;
}

/*
 * The PLL calibration of the DPTX PHY behind an engine's HDMI port. It belongs to the machine and
 * only its live ADT has it, so a tree that carries none gets the ADT's; one with any of its own
 * keeps that. A word the ADT lacks (or has as ~0) is left out: Linux then leaves its field alone.
 */
static T6050_TEXT int t6050_hdmi_phy_cal(void *dt, const char *path)
{
    static const char *const cal[][2] = {
        {"DCOCFG", "apple,pll-dcocfg"}, {"DTCVREG", "apple,pll-dtcvreg"},
        {"DTCCAL", "apple,pll-dtccal"}, {"DCDADJ", "apple,pll-dcdadj"},
        {"DLFCFG", "apple,pll-dlfcfg"}, {"RODCOROLEAKCOMP", "apple,pll-rodcoroleakcomp"},
    };
    int len, node = -1, count = 0;
    char a[32], phy_path[T6050_PATH];

    const fdt32_t *phys = fdt_getprop(dt, kboot_fdt_path_exact(dt, path), "phys", &len);
    int phy = phys && len >= 4 ? fdt_node_offset_by_phandle(dt, fdt32_ld(phys)) : -1;
    if (phy < 0 || fdt_node_check_compatible(dt, phy, "apple,t6050-dptx-phy"))
        return 0;
    for (size_t i = 0; i < ARRAY_SIZE(cal); i++)
        if (fdt_getprop(dt, phy, cal[i][1], NULL))
            return 0;

    /* The ADT's node for it: the same windows, which the ADT lists as dptx, core */
    const fdt64_t *reg = fdt_getprop(dt, phy, "reg", &len);
    for (int i = 0; reg && len == 32 && node < 0 && i < 2; i++) {
        u64 dptx, core;
        snprintf(a, sizeof(a), "/arm-io/lpdptx-phy%d", i);
        if (!t6050_adt_reg(a, 0, &dptx, NULL) && !t6050_adt_reg(a, 1, &core, NULL) &&
            core == fdt64_ld(&reg[0]) && dptx == fdt64_ld(&reg[2]))
            node = adt_path_offset(adt, a);
    }
    if (node < 0) {
        dlog("%s: no ADT node for its HDMI PHY: no PLL calibration\n", path);
        return 0;
    }
    if (fdt_get_path(dt, phy, phy_path, sizeof(phy_path)))
        return -1;
    for (size_t i = 0; i < ARRAY_SIZE(cal); i++) {
        u32 val;
        if (dcp6_adt_u32(node, cal[i][0], &val) || val == ~0U)
            continue;
        if (fdt_setprop_u32(dt, kboot_fdt_path_exact(dt, phy_path), cal[i][1], val))
            return -1;
        count++;
    }
    dlog("%s: %d PLL calibration word(s) from %s\n", phy_path, count, a);
    return 0;
}

/* The apple,t6050-dcpext node whose coprocessor is at `coproc`, or -1 */
static T6050_TEXT int t6050_ext_node(void *dt, u64 coproc)
{
    return t6050_node_at(dt, "apple,t6050-dcpext", coproc);
}

/*
 * The external display engines iBoot leaves running beside the internal display (J714s:
 * dcpext0..3), so that a driver can take each over and stop it for a sleep. A disabled
 * apple,t6050-dcpext node whose coprocessor is ADT dcpextN, running the internal display's
 * image, powered, with its DCP and PIODMA streams (SID 23 on dart-dcpextN, 16 on dart-dispextN)
 * locked on the ADT's roots, gets the firmware version, uuid and its bandwidth scratch, and its
 * node, mailbox and both DARTs are enabled. One that fails a check is left disabled.
 */
static T6050_TEXT int t6050_ext_one(void *dt, int n)
{
    char a[40], b[40];
    u64 coproc, base[2], vm_base, vm_size;
    u32 len = 0, val = 0;
    int node = -1, dart[2];

    snprintf(a, sizeof(a), "/arm-io/dcpext%d/iop-dcpext%d-nub", n, n);
    int nub = adt_path_offset(adt, a);
    const char *uuid = nub < 0 ? NULL : adt_getprop(adt, nub, "uuid", &len);
    if (!dcp6_is_uuid(uuid, len) || strcmp(uuid, t6050.uuid) ||
        dcp6_adt_u32(nub, "running", &val) || val != 1)
        bail("dcpext%d: not running the pinned image\n", n);
    snprintf(a, sizeof(a), "/arm-io/dcpext%d", n);
    if (t6050_adt_reg(a, 0, &coproc, NULL))
        bail("dcpext%d: no ADT reg\n", n);
    node = t6050_ext_node(dt, coproc);
    if (node >= 0 && t6050_available(dt, node)) {
        dlog("dcpext%d: the device tree enables it itself\n", n);
        return 1;
    }
    if (node < 0 || dcp6_status_disabled(dt, node, a))
        bail("dcpext%d: no disabled node at 0x%lx\n", n, coproc);

    /* dart-dcpextN SID 23 maps the engine, dart-dispextN SID 16 its piodma child */
    for (int i = 0; i < 2; i++) {
        snprintf(b, sizeof(b), i ? "/arm-io/dart-dispext%d" : "/arm-io/dart-dcpext%d", n);
        int dn = adt_path_offset(adt, b);
        if (dn < 0 || t6050_adt_reg(b, 0, &base[i], NULL) ||
            dcp6_adt_u64(dn, "vm-base", &vm_base) || dcp6_adt_u64(dn, "vm-size", &vm_size))
            bail("dcpext%d: no %s\n", n, b);
        int user = i ? fdt_subnode_offset(dt, node, "piodma") : node;
        dart[i] =
            user < 0 ? user : dcp6_check_iommu(dt, user, a, i ? 16 : 23, base[i], vm_base, vm_size);
        if (dart[i] < 0)
            return -1;
    }

    /*
     * The engine's power words and their parents' (its DARTs' domains). dispextN has no ADT
     * gates, and iBoot leaves the CPU idling under AUTO_ENABLE (DISPEXTn_CPU 0x1404024f).
     */
    if (t6050_check_ext_live(n, coproc, base))
        return -1;

    /* Its bandwidth agent: the one dispextN's bw_req interrupt names */
    snprintf(b, sizeof(b), "/arm-io/dispext%d", n);
    u32 die = 0, bw = 0, agent = t6050_bw_agent(b, &die);
    int pmc = -1;
    fdt32_t v[4] = {0};
    if (t6050.headless) {
        /*
         * No panel's PMC node: the scratch the node names, in the PMC metadata of dispextN, at
         * the ADT's bandwidth agent. Agents are numbered across both dies; how a die-1 agent's
         * number maps into its die's PMC metadata is not known yet, so a die-1 engine keeps
         * the offset its node names.
         */
        u64 meta, meta_size;
        const fdt32_t *s = fdt_getprop(dt, node, "apple,bw-scratch", (int *)&len);
        if (s && len == sizeof(v)) {
            memcpy(v, s, sizeof(v));
            pmc = fdt_node_offset_by_phandle(dt, fdt32_ld(&v[0]));
        }
        const fdt64_t *r = pmc < 0 ? NULL : fdt_getprop(dt, pmc, "reg", (int *)&len);
        bw = fdt32_ld(&v[3]);
        if (agent && !die) {
            if (bw && bw != agent)
                dlog("dcpext%d: apple,bw-scratch names 0x%x, the ADT's agent is at 0x%x: the "
                     "ADT's is used\n",
                     n, bw, agent);
            bw = agent;
            v[3] = cpu_to_fdt32(bw);
        }
        if (!r || len != 16 || t6050_adt_reg(b, 4, &meta, &meta_size) || fdt64_ld(&r[0]) != meta ||
            fdt64_ld(&r[1]) != meta_size || fdt32_ld(&v[1]) || fdt32_ld(&v[2]) != T6050_NDISP ||
            !t6050_bw_valid(bw, meta_size))
            bail("dcpext%d: apple,bw-scratch is not in %s's PMC metadata\n", n, b);
    } else {
        bw = agent;
        v[0] = cpu_to_fdt32(t6050.pmc_ph);
        v[1] = 0;
        v[2] = cpu_to_fdt32(T6050_NDISP);
        v[3] = cpu_to_fdt32(bw);
        if (!t6050_bw_valid(bw, t6050.pmc_size) || !t6050.pmc_ph)
            bail("dcpext%d: no bandwidth agent scratch\n", n);
    }

    const fdt32_t *mb = fdt_getprop(dt, node, "mboxes", (int *)&len);
    int mbox = mb && len == 4 ? fdt_node_offset_by_phandle(dt, fdt32_ld(mb)) : -1;
    const fdt64_t *mreg = mbox < 0 ? NULL : fdt_getprop(dt, mbox, "reg", (int *)&len);
    if (!mreg || len < 16 || fdt64_ld(&mreg[0]) != coproc + T6050_MBOX)
        bail("dcpext%d: mboxes is not the ASC mailbox\n", n);

    /*
     * An engine with an output scans out through its display DART, after the internal one (or,
     * headless, after the one the display subsystem already lists, which is not added twice)
     */
    fdt32_t scanout[2] = {cpu_to_fdt32(fdt_get_phandle(dt, dart[1])), 0};
    bool output = fdt_getprop(dt, node, "apple,connector-type", NULL);
    const fdt32_t *io =
        fdt_getprop(dt, kboot_fdt_path_exact(dt, t6050.path[T6050_DISP]), "iommus", (int *)&len);
    for (u32 i = 0; output && io && i + 2 <= len / 4; i += 2)
        output = fdt32_ld(&io[i]) != fdt32_ld(&scanout[0]) || fdt32_ld(&io[i + 1]);

    /* Offsets move as properties grow: each target by its exact path again (headless: its PMC) */
    char path[5][T6050_PATH];
    int targets[5] = {node, mbox, dart[0], dart[1], pmc}, ntargets = t6050.headless ? 5 : 4;
    for (int i = 0; i < ntargets; i++)
        if (fdt_get_path(dt, targets[i], path[i], T6050_PATH))
            return -1;
    if (firmware_set_fdt(dt, kboot_fdt_path_exact(dt, path[0]), "apple,firmware-version",
                         t6050.dcp_fw) ||
        firmware_set_fdt(dt, kboot_fdt_path_exact(dt, path[0]), "apple,firmware-compat",
                         t6050.dcp_fw) ||
        fdt_setprop(dt, kboot_fdt_path_exact(dt, path[0]), "apple,firmware-uuid", t6050.uuid,
                    strlen(t6050.uuid) + 1) ||
        fdt_setprop(dt, kboot_fdt_path_exact(dt, path[0]), "apple,bw-scratch", v, sizeof(v)))
        return -1;
    if (output && fdt_appendprop(dt, kboot_fdt_path_exact(dt, t6050.path[T6050_DISP]), "iommus",
                                 scanout, sizeof(scanout)))
        return -1;
    for (int i = 0; i < ntargets; i++)
        if (fdt_setprop_string(dt, kboot_fdt_path_exact(dt, path[i]), "status", "okay"))
            return -1;
    /* The Type-C display routes the tree asks for (an empty typec-routes), from the ADT */
    int routes = kboot_dcp_typec_routes(dt, path[0], a);
    if (routes < 0)
        return -1;
    /*
     * The HDMI port's fixed route (its converter's hotplug input). An engine with typec-routes
     * too (J714s dcpext0) gets its fixed route on its own: its Type-C routes, which the tree may
     * describe and enable itself or leave to an atc-handoff group, do not hold it back.
     */
    int self = kboot_fdt_path_exact(dt, path[0]);
    bool hdmi = fdt_getprop(dt, self, "hdmi-hpd-gpios", NULL);
    bool typec = fdt_subnode_offset(dt, self, "typec-routes") >= 0;
    if ((t6050.headless || routes || (hdmi && !typec)) && t6050_route(dt, path[0], n, false))
        return -1;
    if (hdmi && typec && t6050_route(dt, path[0], n, true))
        return -1;
    if (hdmi && t6050_hdmi_phy_cal(dt, path[0]))
        return -1;
    dlog("dcpext%d handed off: bw-scratch 0x%x\n", n, bw);
    return 0;
}

/*
 * Each engine but `skip` in its own transaction, after the internal display's (or the first's).
 * One the device tree enables itself is left to it (t6050_ext_version()).
 */
static T6050_TEXT void t6050_ext_handoff(void *dt, int engines, int skip)
{
    for (int n = 0; n < engines; n++) {
        if (n == skip)
            continue;
        void *scratch = dcp6_scratch(dt);
        int ret = scratch ? t6050_ext_one(scratch, n) : -1;
        if (ret && scratch)
            free(scratch);
        if (ret > 0)
            continue;
        if (ret || dcp6_commit(dt, scratch))
            dlog("dcpext%d stays with iBoot: no handoff\n", n);
        else
            t6050.ext_aura |= 1u << n;
    }
}

#ifdef ESP_STAGE2
/*
 * Node `n` is the PMC metadata: reg <pmc size>, 3 cells, and that window reaching the CPU at the
 * ADT's address through every bus above it (t6050_identity_reg()), as the OS resolves
 * apple,bw-scratch: an identity bus below a translating one does not match.
 */
static T6050_TEXT bool t6050_pmc_matches(void *dt, int n)
{
    int len;
    const fdt64_t *reg = fdt_getprop(dt, n, "reg", &len);
    if (!reg || len != 16 || fdt64_ld(&reg[0]) != t6050.pmc ||
        fdt64_ld(&reg[1]) != t6050.pmc_size || !t6050_identity_reg(dt, n))
        return false;
    const fdt32_t *cells = fdt_getprop(dt, n, "#apple,bw-scratch-cells", &len);
    return cells && len == 4 && fdt32_ld(cells) == 3;
}

/*
 * A device tree whose dcp and disp0 are enabled already: a kernel that adopts the internal DCP on
 * its own. The external engines run the same image and are still handed off. They need the PMC
 * metadata node their bandwidth scratch points into, which only the internal handoff publishes:
 * published here beside the dcp, or a matching node already there or on another bus reused. Returns
 * 0 with t6050.pmc_ph set; nonzero, with the device tree unchanged, if it is not that case.
 * Built into the ESP Stage 2 only: a Stage 1 booting Linux directly leaves such a tree's external
 * engines with iBoot.
 */
static T6050_TEXT int t6050_adopted(void *dt)
{
    char name[40], parent[T6050_PATH], node[T6050_PATH + 40];
    int dcp = kboot_fdt_path_exact(dt, "dcp");
    int disp = kboot_fdt_path_exact(dt, "disp0");
    u32 ph = 0;

    if (dcp < 0 || disp < 0 || fdt_node_check_compatible(dt, dcp, dcp6.soc->dcp_compat) ||
        fdt_node_check_compatible(dt, disp, dcp6.soc->disp_compat) || !t6050_available(dt, dcp) ||
        !t6050_available(dt, disp) || !t6050.pmc || !t6050.pmc_size ||
        fdt_get_path(dt, dcp, t6050.path[T6050_DCP], T6050_PATH) ||
        fdt_get_path(dt, disp, t6050.path[T6050_DISP], T6050_PATH))
        return -1;
    /* As t6050_check_dt(): the dcp's windows reach the CPU at their own addresses */
    if (dcp6_cells_2_2(dt, dcp, "dcp") || !t6050_identity_reg(dt, dcp))
        bail("dcp is not on an identity-mapped bus: external engines not handed off\n");

    strcpy(parent, t6050.path[T6050_DCP]);
    *strrchr(parent, '/') = 0;
    snprintf(name, sizeof(name), "pmc-metadata@%lx", t6050.pmc);
    snprintf(node, sizeof(node), "%s/%s", parent, name);

    void *scratch = dcp6_scratch(dt);
    if (!scratch)
        return -1;
    /*
     * One beside the dcp decides; otherwise a matching one elsewhere. Either, and a new one, must
     * reach the CPU at the ADT's address through every bus above it (t6050_pmc_matches()).
     */
    int n = kboot_fdt_path_exact(scratch, node);
    for (int o = 0; n < 0 && (o = fdt_next_node(scratch, o, NULL)) >= 0;)
        if (!strcmp(fdt_get_name(scratch, o, NULL), name) && t6050_pmc_matches(scratch, o))
            n = o;
    if (n >= 0) {
        if (t6050_pmc_matches(scratch, n)) {
            ph = fdt_get_phandle(scratch, n);
            if (!ph &&
                (fdt_generate_phandle(scratch, &ph) || fdt_setprop_u32(scratch, n, "phandle", ph)))
                ph = 0;
        }
    } else {
        fdt64_t reg[2] = {cpu_to_fdt64(t6050.pmc), cpu_to_fdt64(t6050.pmc_size)};
        ph = t6050_add_node(scratch, parent[0] ? parent : "/", name);
        n = kboot_fdt_path_exact(scratch, node);
        if (!ph || fdt_setprop(scratch, n, "reg", reg, sizeof(reg)) ||
            fdt_setprop_u32(scratch, n, "#apple,bw-scratch-cells", 3) ||
            !t6050_pmc_matches(scratch, kboot_fdt_path_exact(scratch, node)))
            ph = 0;
    }
    if (!ph) {
        free(scratch);
        bail("%s: could not publish the PMC metadata for the external engines\n", node);
    }
    if (dcp6_commit(dt, scratch))
        return -1;
    t6050.pmc_ph = ph;
    return 0;
}
#endif /* ESP_STAGE2 */

/*
 * The ADT dcpextN index whose coprocessor is at `node`'s identity-mapped reg[0], or -1.
 * When `unique` is non-NULL, sets `*unique` to whether `node` is the only apple,t6050-dcpext
 * node at that coprocessor address.
 */
static T6050_TEXT int t6050_ext_index(void *dt, int node, bool *unique)
{
    int len;
    const fdt64_t *reg = fdt_getprop(dt, node, "reg", &len);
    if (unique)
        *unique = false;
    if (!reg || len < 16 || !t6050_identity_reg(dt, node))
        return -1;
    u64 coproc = fdt64_ld(&reg[0]);
    if (unique)
        *unique = t6050_node_at(dt, "apple,t6050-dcpext", coproc) == node;
    for (int n = 0; n < T6050_ENGINES; n++) {
        char a[32];
        u64 adt_coproc;
        snprintf(a, sizeof(a), "/arm-io/dcpext%d", n);
        if (!t6050_adt_reg(a, 0, &adt_coproc, NULL) && adt_coproc == coproc)
            return n;
    }
    return -1;
}

/* Whether `ph` is the display DART node matching `dart_addr` (an identity-mapped t8110 DART) */
static T6050_TEXT bool t6050_dart_at(void *dt, u32 ph, u64 dart_addr)
{
    int dart = fdt_node_offset_by_phandle(dt, ph), rlen = 0;
    const fdt64_t *reg = dart < 0 ? NULL : fdt_getprop(dt, dart, "reg", &rlen);
    return reg && rlen >= 16 && !fdt_node_check_compatible(dt, dart, "apple,t8110-dart") &&
           t6050_identity_reg(dt, dart) && fdt64_ld(&reg[0]) == dart_addr;
}

/*
 * Remove any scanout reference to a rejected external engine `ext` (index `n`, or -1) from every
 * apple,display-subsystem node's `iommus`. Matches by `ext`'s piodma `iommus` phandle and, when
 * `n >= 0`, by `/arm-io/dart-dispextN` address, never dropping `/arm-io/dart-disp0`.
 */
static T6050_TEXT int t6050_drop_ext_scanout(void *dt, int ext, int n, bool *changed)
{
    int pio = fdt_subnode_offset(dt, ext, "piodma"), plen = 0;
    const fdt32_t *p = pio < 0 ? NULL : fdt_getprop(dt, pio, "iommus", &plen);
    u32 pio_ph = p && plen >= 8 ? fdt32_ld(&p[0]) : 0;
    u64 dispext_addr = 0, disp0_addr = 0;
    bool has_dispext = false, has_disp0 = false;

    if (n >= 0) {
        char a[32];
        snprintf(a, sizeof(a), "/arm-io/dart-dispext%d", n);
        has_dispext = !t6050_adt_reg(a, 0, &dispext_addr, NULL);
    }
    has_disp0 = !t6050_adt_reg("/arm-io/dart-disp0", 0, &disp0_addr, NULL);

    int ret = 0;

    for (int disp = fdt_node_offset_by_compatible(dt, -1, "apple,display-subsystem"); disp >= 0;
         disp = fdt_node_offset_by_compatible(dt, disp, "apple,display-subsystem")) {
        int len = 0;
        fdt32_t *io = fdt_getprop_w(dt, disp, "iommus", &len);
        if (!io || len <= 0 || len % 8)
            continue;
        int nkept = 0;
        bool dropped = false;
        for (int i = 0; i < len / 4; i += 2) {
            u32 ph = fdt32_ld(&io[i]);
            bool is_disp0 = has_disp0 && t6050_dart_at(dt, ph, disp0_addr);
            bool match = !is_disp0 && ((pio_ph && ph == pio_ph) ||
                                       (has_dispext && t6050_dart_at(dt, ph, dispext_addr)));
            if (match) {
                dropped = true;
                continue;
            }
            if (nkept != i)
                memmove(&io[nkept], &io[i], 2 * sizeof(io[0]));
            nkept += 2;
        }
        if (!dropped)
            continue;
        if (nkept) {
            void *prop_data;
            if (fdt_setprop_placeholder(dt, disp, "iommus", nkept * (int)sizeof(io[0]),
                                        &prop_data)) {
                ret = -1;
                continue;
            }
            *changed = true;
        } else {
            if (fdt_delprop(dt, disp, "iommus")) {
                ret = -1;
                continue;
            }
            *changed = true;
            if (t6050_available(dt, disp) && fdt_setprop_string(dt, disp, "status", "disabled")) {
                if (fdt_del_node(dt, disp)) {
                    ret = -1;
                    continue;
                }
                disp = -1;
            }
        }
    }
    return ret;
}

/*
 * Walk apple,t6050-dcpext nodes in `dt`: return the count, or a negative FDT error.
 * Stores `target`'s 0-based ordinal in `*ord` when `ord` is set, and the offset of the
 * `want_ord`-th node in `*found` when `found` is set.
 */
static T6050_TEXT int t6050_ext_walk(void *dt, int target, int *ord, int want_ord, int *found)
{
    int count = 0, o = -1;

    if (ord)
        *ord = -1;
    if (found)
        *found = -FDT_ERR_NOTFOUND;
    while ((o = fdt_node_offset_by_compatible(dt, o, "apple,t6050-dcpext")) >= 0) {
        if (ord && o == target)
            *ord = count;
        if (found && count == want_ord)
            *found = o;
        count++;
    }
    return o == -FDT_ERR_NOTFOUND ? count : o;
}

/*
 * Disable (or delete via fdt_del_node() on a packed DT where status = "disabled" cannot fit)
 * `at` (ADT index `n`, or -1) and drop it from every display-subsystem scanout `iommus`.
 * Returns -1 on FDT error, 1 if an enclosing display-subsystem node was deleted (caller must
 * rescan from the top), or 0 otherwise.
 */
static T6050_TEXT int t6050_ext_disable(void *dt, int at, int n, bool *changed, const char *why)
{
    int ord, total = t6050_ext_walk(dt, at, &ord, -1, NULL);
    const char *name = fdt_get_name(dt, at, NULL);
    if (total < 0 || ord < 0)
        return -1;
    if (n < 0)
        dlog("external engine %s %s: disabling\n", name ? name : "(unknown)", why);
    else
        dlog("dcpext%d %s: disabling and keeping out of scanout\n", n, why);
    if (t6050_drop_ext_scanout(dt, at, n, changed))
        dlog("could not drop %s from display scanout\n", name ? name : "external engine");
    int after = t6050_ext_walk(dt, -1, NULL, ord, &at);
    if (after < 0)
        return -1;
    if (after != total)
        /* A deleted display-subsystem node enclosed an engine: re-scan from the top. */
        return 1;
    if (at < 0 || (fdt_setprop_string(dt, at, "status", "disabled") && fdt_del_node(dt, at)))
        return -1;
    *changed = true;
    return 0;
}

/*
 * Disable every available apple,t6050-dcpext node already enabled in the input DT (not one Aura
 * just enabled via t6050_ext_one()) that has no identity-mapped ADT match or fails
 * t6050_check_ext_adt(), and strip it from any display-subsystem scanout iommus. Runs on a
 * scratch copy when available (falling back to editing `dt` in place if scratch allocation fails)
 * before firmware-version writes, independent of os_firmware and without rolling back if a packed
 * DT lacks room for a firmware-version update or if scanout cleanup fails. Shrinking iommus
 * first frees space in packed trees; if setting status = "disabled" still hits NOSPACE (e.g.
 * absent status), delete the rejected node instead so Linux never probes it.
 */
static T6050_TEXT void t6050_ext_reject(void *dt)
{
    void *scratch = NULL;
    bool in_place = false, changed = false;
    u32 ambig = 0;
    int err = 0, at = -1;

    /*
     * Record ambiguous ADT mappings before mutating or deleting nodes can make a survivor look
     * unique.
     */
    while ((at = fdt_node_offset_by_compatible(dt, at, "apple,t6050-dcpext")) >= 0) {
        bool unique;
        int n = t6050_ext_index(dt, at, &unique);
        if (n >= 0 && !unique)
            ambig |= 1u << n;
    }
    if (at != -FDT_ERR_NOTFOUND) {
        dlog("could not disable rejected external engines: nothing changed\n");
        return;
    }

    at = fdt_node_offset_by_compatible(dt, -1, "apple,t6050-dcpext");
    while (at >= 0) {
        void *cur = scratch ? scratch : dt;
        if (!t6050_available(cur, at)) {
            at = fdt_node_offset_by_compatible(cur, at, "apple,t6050-dcpext");
            continue;
        }
        bool unique;
        int n = t6050_ext_index(cur, at, &unique);
        if (n >= 0 && unique && !(ambig & (1u << n)) &&
            ((t6050.ext_aura & (1u << n)) || !t6050_check_ext_adt(n))) {
            at = fdt_node_offset_by_compatible(cur, at, "apple,t6050-dcpext");
            continue;
        }
        if (!scratch && !in_place) {
            scratch = dcp6_scratch(dt);
            if (scratch)
                cur = scratch;
            else
                in_place = true;
        }
        if (t6050_ext_disable(cur, at, n, &changed,
                              n < 0 ? "has no matching ADT dcpextN" : "rejected") < 0) {
            err = -1;
            break;
        }
        at = fdt_node_offset_by_compatible(cur, -1, "apple,t6050-dcpext");
    }
    if (err || (at < 0 && at != -FDT_ERR_NOTFOUND))
        dlog("could not disable rejected external engines%s\n",
             changed ? " (partial)" : ": nothing changed");
    if (scratch && changed)
        dcp6_commit(dt, scratch);
    else
        free(scratch);
}

/*
 * Write `fw` to `apple,firmware-compat` and any existing `apple,firmware-version` on `at` in one
 * scratch transaction. Returns 0 on success, -1 if scratch allocation, any FDT property write, or
 * commit failed (leaving `dt` untouched and `scratch` freed).
 */
static T6050_TEXT int t6050_ext_version_one(void *dt, int at, const struct fw_version_info *fw)
{
    static const char *const props[] = {"apple,firmware-compat", "apple,firmware-version"};
    void *scratch = dcp6_scratch(dt);
    int err = 0;

    if (!scratch)
        return -1;
    for (size_t i = 0; !err && i < ARRAY_SIZE(props); i++) {
        /* apple,firmware-compat (props[0]) always; apple,firmware-version only if present */
        if (i && !fdt_getprop(scratch, at, props[i], NULL))
            continue;
        err = firmware_set_fdt(scratch, at, props[i], fw);
    }
    if (err || dcp6_commit(dt, scratch)) {
        if (err)
            free(scratch);
        return -1;
    }
    return 0;
}

/*
 * External engines the device tree enables itself (the J716c's) run this boot's firmware, but
 * the tree names the build it was written for in their apple,firmware-compat, from which the
 * driver picks their method IDs. Set it to this boot's version on every such engine that passes
 * the ADT running/uuid and placement checks, adding it where the tree left it out (the driver
 * has no method table without it), and rewrite apple,firmware-version where the node has one,
 * whatever their number of cells, as t6050_publish() does for the internal dcp. An available
 * engine with no valid ADT match or failing the ADT running/uuid or placement checks is disabled
 * and stripped from any display-subsystem scanout iommus first by t6050_ext_reject(), even on an
 * unknown stub. A node not available (status absent, "okay" or "ok") is t6050_ext_one()'s.
 * Each surviving engine's version edit runs in its own scratch transaction; if the live/ADT check
 * fails during versioning or if allocation, writing, or commit fails, that engine is disabled (or
 * deleted on a packed DT) and stripped from scanout rather than leaving stale apple,firmware-compat
 * enabled. The version is the DCP ABI of the image row this boot picked (t6050_pick_image(); the
 * engines must run that image), or the OS firmware's when no row was picked.
 */
static T6050_TEXT void t6050_ext_version(void *dt)
{
    const struct fw_version_info *fw = t6050.dcp_fw ? t6050.dcp_fw : &os_firmware;
    u32 done = 0;
    int count = 0, err = 0, at = -1;

    t6050_ext_reject(dt);

    if (fw->version == V_UNKNOWN || !fw->num_length) {
        dlog("firmware %s is unknown: the external engines keep the tree's version\n", fw->string);
        return;
    }
    while ((at = fdt_node_offset_by_compatible(dt, at, "apple,t6050-dcpext")) >= 0) {
        bool unique;
        if (!t6050_available(dt, at))
            continue;
        int n = t6050_ext_index(dt, at, &unique);
        if (n < 0 || !unique || ((t6050.ext_aura | done) & (1u << n)))
            continue;
        const char *why = NULL;
        if (t6050_check_ext_adt(n)) {
            why = "rejected";
        } else if (t6050_ext_version_one(dt, at, fw)) {
            why = "could not take firmware version";
        } else {
            done |= 1u << n;
            count++;
        }
        if (why) {
            bool dummy = false;
            if (t6050_ext_disable(dt, at, n, &dummy, why) < 0) {
                err = -1;
                break;
            }
        }
        at = -1;
    }
    /* Only -FDT_ERR_NOTFOUND is a walk's normal end */
    if (err || at != -FDT_ERR_NOTFOUND)
        dlog("could not give the external engines the firmware version\n");
    if (count)
        dlog("firmware %s on %d external engine(s) the device tree enables\n", fw->string, count);
}

/* Any failure leaves the display nodes disabled: the boot framebuffer keeps the panel */
static T6050_TEXT void t6050_handoff(void *dt, bool prewired)
{
    memset(&t6050, 0, sizeof(t6050));
    t6050.prewired = prewired;
    int adt_ok = !t6050_check_adt();
    if (adt_ok && !t6050_check_dt(dt) && !t6050_check_darts(dt)) {
        void *scratch = dcp6_scratch(dt);
        if (scratch && t6050_publish(scratch)) {
            dlog("DT write failed (full?)\n");
            free(scratch);
        } else if (scratch && !dcp6_commit(dt, scratch)) {
            dlog("internal display handed off: firmware %s, bw-scratch 0x%lx+0x%x, %u clock(s), "
                 "%u nits\n",
                 os_firmware.string, t6050.pmc, t6050.bw_offset, t6050.nclk, t6050.nits);
            if (t6050.ext)
                t6050_ext_handoff(dt, 4, -1);
            else
                dlog("external display engines not handed off on firmware %s\n",
                     os_firmware.string);
            return;
        }
    }
    if (t6050_setprop(dt, -1, T6050_STATUS, "refused", sizeof("refused")))
        dlog("could not set /chosen/" T6050_STATUS "\n");
#ifdef ESP_STAGE2
    if (adt_ok && t6050.ext && !t6050_adopted(dt)) {
        dlog("dcp and disp0 are enabled already: the kernel adopts the internal DCP; handing off "
             "the external engines\n");
        t6050_ext_handoff(dt, 4, -1);
        return;
    }
#endif
    dlog("internal display handoff refused; the boot framebuffer keeps the panel\n");
}

/*
 * The external engine named by the active boot simple-framebuffer's `display` property:
 *   >= 0  unique apple,t6050-dcpext engine matching ADT dcpextN
 *   -2    no active boot simple-framebuffer, or it has no `display` property
 *   -1    `display` property is present but malformed or does not resolve to a unique dcpextN
 */
static T6050_TEXT int t6050_simplefb_engine(void *dt)
{
    char path[48];
    int len = 0;

    snprintf(path, sizeof(path), "/chosen/framebuffer@%lx", kboot_fb_base());
    int fb = kboot_fdt_path_exact(dt, path);
    if (fb < 0 || fdt_node_check_compatible(dt, fb, "simple-framebuffer") ||
        !t6050_available(dt, fb))
        return -2;
    const fdt32_t *ph = fdt_getprop(dt, fb, "display", &len);
    if (!ph)
        return -2;
    if (len != 4)
        return -1;
    int node = fdt_node_offset_by_phandle(dt, fdt32_ld(ph));
    if (node < 0 || fdt_node_check_compatible(dt, node, "apple,t6050-dcpext"))
        return -1;
    bool unique;
    int n = t6050_ext_index(dt, node, &unique);
    return n >= 0 && unique ? n : -1;
}

/*
 * A board without a panel (Mac Studio: J775D, J775c): its device tree has no dcp or disp0 alias,
 * and its display subsystem scans out through external engines' display DARTs. iBoot leaves the
 * external engines running (on the J775D, dcpext0..3 on die 0, dcpext4..7 on die 1). The scanout
 * engine is handed off as t6050_ext_one() hands off an engine beside a panel, in one transaction
 * with the subsystem, and /vram, which holds the boot framebuffer, becomes their "framebuffer".
 * Only then is each other engine the device tree describes handed off, on its own. Each keeps the
 * bandwidth scratch its node names, in its own die's PMC metadata. The table row is the one of
 * this OS firmware and the image the scanout engine runs; every other engine handed off must run
 * that image too.
 *
 * The board is chosen by that property, not by name:
 * - An engine whose live scanout aura owns or inherited comes first (t6050_scanout_engine()).
 * - When the display subsystem lists a single display DART (stream 0), that engine is selected
 *   unless an active boot simple-framebuffer's `display` property disagrees or is malformed.
 * - When the display subsystem lists multiple display DARTs, an active boot simple-framebuffer's
 *   `display` property must unambiguously name one unique apple,t6050-dcpext engine whose display
 *   DART appears in `iommus` with stream 0; otherwise refuse (-1) without guessing.
 */
static T6050_TEXT int t6050_headless_engine(void *dt)
{
    int len = 0;
    char a[40];

    int disp = fdt_node_offset_by_compatible(dt, -1, "apple,display-subsystem");
    const fdt32_t *io = disp < 0 ? NULL : fdt_getprop(dt, disp, "iommus", &len);
    if (!io || len < 8 || (len % 8))
        return -1;
    int fb_engine = t6050_simplefb_engine(dt);
    if (fb_engine == -1)
        return -1;
    if (len == 8) {
        if (fdt32_ld(&io[1]))
            return -1;
        u32 ph = fdt32_ld(&io[0]);
        for (int n = 0; n < T6050_ENGINES; n++) {
            u64 base;
            snprintf(a, sizeof(a), "/arm-io/dart-dispext%d", n);
            if (!t6050_adt_reg(a, 0, &base, NULL) && t6050_dart_at(dt, ph, base))
                return fb_engine == -2 || fb_engine == n ? n : -1;
        }
        return -1;
    }
    if (fb_engine < 0)
        return -1;
    u64 base;
    snprintf(a, sizeof(a), "/arm-io/dart-dispext%d", fb_engine);
    if (t6050_adt_reg(a, 0, &base, NULL))
        return -1;
    for (int i = 0; i < len / 4; i += 2) {
        if (!fdt32_ld(&io[i + 1]) && t6050_dart_at(dt, fdt32_ld(&io[i]), base))
            return fb_engine;
    }
    return -1;
}

/* The ADT path of the DCP this stage's own modeset scanned out on (dt_set_display_scanout()) */
static const char *t6050_scanout_dcp;

void dt_set_display_scanout(const char *adt_dcp)
{
    t6050_scanout_dcp = adt_dcp;
}

/*
 * The external engine this stage's own completed modeset scanned out on (the HDMI port's
 * engine, display_route.h), or -1. It takes the boot framebuffer over whichever engine's display
 * DART the device tree gave the display subsystem when the two differ. On the J775c they are the
 * same engine: the HDMI route takes dcpext0, whose display DART the tree gives the subsystem.
 */
static T6050_TEXT int t6050_scanout_engine(void)
{
    char a[24];

    if (!t6050_scanout_dcp)
        return -1;
    for (int n = 0; n < T6050_ENGINES; n++) {
        snprintf(a, sizeof(a), "/arm-io/dcpext%d", n);
        if (!strcmp(a, t6050_scanout_dcp))
            return n;
    }
    return -1;
}

/*
 * The scanout engine's display DART (ADT dart-dispextN) in the display subsystem's iommus, added
 * with stream 0 when the device tree gave the subsystem another engine's, so that the subsystem's
 * DMA view is the pipe that scans the framebuffer out.
 */
static T6050_TEXT int t6050_scanout_iommu(void *dt, int engine)
{
    char a[40];
    u64 base;
    int len = 0;

    snprintf(a, sizeof(a), "/arm-io/dart-dispext%d", engine);
    int disp = kboot_fdt_path_exact(dt, t6050.path[T6050_DISP]);
    int dart = t6050_adt_reg(a, 0, &base, NULL) ? -1 : t6050_node_at(dt, "apple,t8110-dart", base);
    u32 ph = dart < 0 ? 0 : fdt_get_phandle(dt, dart);
    const fdt32_t *io = disp < 0 ? NULL : fdt_getprop(dt, disp, "iommus", &len);
    if (!ph || !io || len % 8)
        bail("dcpext%d: no %s node, or no display subsystem iommus\n", engine, a);
    for (int i = 0; i < len / 4; i += 2)
        if (fdt32_ld(&io[i]) == ph)
            return 0;
    fdt32_t add[2] = {cpu_to_fdt32(ph), 0};
    if (fdt_appendprop(dt, disp, "iommus", add, sizeof(add)))
        return -1;
    dlog("dcpext%d: its display DART added to the display subsystem\n", engine);
    return 0;
}

/* The boot framebuffer's simple-framebuffer node names the engine that scans it out */
static T6050_TEXT int t6050_scanout_simplefb(void *dt, int node)
{
    char path[48];
    u32 ph = fdt_get_phandle(dt, node);

    if (!ph && (fdt_generate_phandle(dt, &ph) || fdt_setprop_u32(dt, node, "phandle", ph)))
        return -1;
    snprintf(path, sizeof(path), "/chosen/framebuffer@%lx", kboot_fb_base());
    int fb = kboot_fdt_path_exact(dt, path);
    if (fb < 0 || fdt_node_check_compatible(dt, fb, "simple-framebuffer"))
        bail("no %s simple-framebuffer\n", path);
    return fdt_setprop_u32(dt, fb, "display", ph);
}

/* The display subsystem, that engine's image, /vram: the engine */
static T6050_TEXT int t6050_headless_check(void *dt, int engine, u64 *vram, u64 *vram_size)
{
    u32 len = 0;
    char a[40];

    int disp = fdt_node_offset_by_compatible(dt, -1, "apple,display-subsystem");
    if (fdt_getprop(dt, disp, "memory-region", NULL) ||
        fdt_get_path(dt, disp, t6050.path[T6050_DISP], T6050_PATH))
        bail("the display subsystem has a memory-region\n");
    if (dcp6_status_disabled(dt, disp, "the display subsystem"))
        return -1;

    snprintf(a, sizeof(a), "/arm-io/dcpext%d/iop-dcpext%d-nub", engine, engine);
    int nub = adt_path_offset(adt, a);
    const char *uuid = nub < 0 ? NULL : adt_getprop(adt, nub, "uuid", &len);
    if (!t6050_pick_image(uuid, len) || !t6050.ext)
        bail("OS firmware %s with dcpext%d image %s is not a known pair for external engines\n",
             os_firmware.string, engine, dcp6_is_uuid(uuid, len) ? uuid : "(none)");

    if (t6050_check_vram(vram, vram_size) || dcp6_resv_conflict(dt, *vram, *vram_size, "/vram"))
        bail("no /vram holding the boot framebuffer\n");
    /* As on the internal path (t6050_check_adt()): the framebuffer stays out of the OS's RAM */
    if (dcp6_overlaps(*vram, *vram_size, cur_boot_args.phys_base, cur_boot_args.mem_size))
        bail("/vram 0x%lx+0x%lx lies in the OS's RAM\n", *vram, *vram_size);
    return engine;
}

/* With that engine handed off in `dt`: /vram as its and the subsystem's framebuffer, both enabled
 */
static T6050_TEXT int t6050_headless_publish(void *dt, int engine, u64 vram, u64 vram_size)
{
    char a[24], name[40], path[T6050_PATH];
    u64 coproc;

    snprintf(a, sizeof(a), "/arm-io/dcpext%d", engine);
    int node = t6050_adt_reg(a, 0, &coproc, NULL) ? -1 : t6050_ext_node(dt, coproc);
    if (node < 0 || fdt_getprop(dt, node, "memory-region", NULL) ||
        fdt_get_path(dt, node, path, sizeof(path)))
        return -1;
    snprintf(name, sizeof(name), "framebuffer@%lx", vram);
    fdt32_t fb = cpu_to_fdt32(dcp6_add_resv(dt, name, vram, vram_size, "framebuffer"));
    const char *users[2] = {path, t6050.path[T6050_DISP]};
    for (int i = 0; i < 2; i++)
        if (!fb || fdt_setprop(dt, kboot_fdt_path_exact(dt, users[i]), "memory-region", &fb, 4) ||
            fdt_setprop(dt, kboot_fdt_path_exact(dt, users[i]), "memory-region-names",
                        "framebuffer", sizeof("framebuffer")))
            return -1;
    if (t6050.scanout && (t6050_scanout_iommu(dt, engine) ||
                          t6050_scanout_simplefb(dt, kboot_fdt_path_exact(dt, path))))
        return -1;
    if (t6050_setprop(dt, T6050_DISP, "status", "okay", sizeof("okay")))
        return -1;
    return t6050_setprop(dt, -1, T6050_STATUS, "published", sizeof("published"));
}

/* Any failure leaves every display node disabled: the boot framebuffer keeps the display */
static T6050_TEXT void t6050_headless_handoff(void *dt, int engine, bool scanout)
{
    u64 vram, vram_size;

    memset(&t6050, 0, sizeof(t6050));
    t6050.headless = true;
    t6050.scanout = scanout;
    engine = t6050_headless_check(dt, engine, &vram, &vram_size);
    void *scratch = engine < 0 ? NULL : dcp6_scratch(dt);
    if (scratch && (t6050_ext_one(scratch, engine) ||
                    t6050_headless_publish(scratch, engine, vram, vram_size))) {
        free(scratch);
    } else if (scratch && !dcp6_commit(dt, scratch)) {
        t6050.ext_aura |= 1u << engine;
        dlog("dcpext%d handed off with the display subsystem: firmware %s, framebuffer "
             "0x%lx+0x%lx\n",
             engine, os_firmware.string, vram, vram_size);
        t6050_ext_handoff(dt, T6050_ENGINES, engine);
        return;
    }
    if (t6050_setprop(dt, -1, T6050_STATUS, "refused", sizeof("refused")))
        dlog("could not set /chosen/" T6050_STATUS "\n");
    dlog("display handoff refused; the boot framebuffer keeps the display\n");
}

/* Always returns 0: nothing here may stop the boot */
int dt_set_display_handoff(void *dt)
{
    memset(&dcp6, 0, sizeof(dcp6));

    for (size_t i = 0; i < ARRAY_SIZE(dcp_socs) && !dcp6.soc; i++)
        if (!fdt_node_check_compatible(dt, 0, dcp_socs[i]->compat))
            dcp6.soc = dcp_socs[i];
    if (!dcp6.soc)
        return 0;

    if (dcp6.soc->chip == T8122 && dcp25_selected(dt))
        dcp6.soc = &dcp_soc_j613_25g83;
    if (dcp6.soc == &dcp_soc_t6034 && firmware_os_components() == V27_2)
        dcp6.soc = &dcp_soc_t6034_27;

    if (dcp6.soc->t6050) {
        if (chip_id != T6050)
            return 0;
        memset(&t6050, 0, sizeof(t6050));
        dcp6_find_nubs();
        dcp6_reserve_oslogs(dt);
        int engine;
        if (fdt_get_alias(dt, "dcp") && fdt_get_alias(dt, "disp0"))
            t6050_handoff(dt, false);
        else if ((engine = t6050_scanout_engine()) >= 0)
            t6050_headless_handoff(dt, engine, true);
        else if ((engine = t6050_headless_engine(dt)) >= 0)
            t6050_headless_handoff(dt, engine, false);
        else if (t6050_prewired(dt))
            t6050_handoff(dt, true);
        else
            dlog("the device tree does not describe the internal display: no handoff\n");
        t6050_ext_version(dt);
        return 0;
    }

    dcp6.fw = dcp6_select_fw(dcp6.soc);

    if (dcp6.soc->chip_gate && chip_id != dcp6.soc->chip) {
        dlog("not a %s (chip 0x%x): nothing done\n", dcp6.soc->boards_desc, chip_id);
        return 0;
    }
    if (dcp6.soc->chip_gate && !dcp6_adt_describes()) {
        dlog("the ADT has no /arm-io/dcp, iop-dcp-nub or disp0: nothing done\n");
        return 0;
    }

    /* Reject unsupported firmware before reserving __OS_LOG or touching registers. */
    if (!dcp6.soc->optin && !dcp6.fw) {
        dlog("no qualified OS firmware for %s: nothing done\n", dcp6.soc->dcp_compat);
        return 0;
    }

    if (!dcp6.soc->optin && !dcp6_dt_describes(dt)) {
        dlog("the device tree does not describe the display block (dcp %s, disp0 %s): nothing "
             "done\n",
             dcp6.soc->dcp_compat, dcp6.soc->disp_compat);
        return 0;
    }

    if (dcp6.fw && dcp6.fw->disp0_clocks && !t6041_dcpext_only() && !dcp6_disp0_profile_ok())
        return 0;

    bool armed = dcp6_armed(dt);
    if (!dcp6.soc->always && !armed) {
        if (dcp6.soc->oslog_always) {
            dcp6_find_nubs();
            dcp6_reserve_oslogs(dt);
        }
        dlog("not armed (no chosen.%s=1): no display handoff\n", dcp6.soc->optin);
        return 0;
    }

    if (dcp6.soc->describe)
        dcp6_describe();
    dcp6_find_nubs();
    dcp6_reserve_oslogs(dt);
    dcp6_check_hw();
    dcp6.no_panel = t6041_headless_sleep_host(dt);
    dcp6_dry_run();

    if (armed && t6041_headless(dt) && !dcp6.no_panel)
        dlog("no panel: the internal DCP is not handed over\n");
    else if (armed)
        dcp6_handoff(dt);
    else
        dlog("not armed (no chosen.%s=1): no display handoff\n", dcp6.soc->optin);
    if (dcp6.soc->ext)
        dcpext6_handoffs(dt);
    if (dcp6.soc == &dcp_soc_t6041 || dcp6.soc == &dcp_soc_t6041_max)
        t6041_ext_handoffs(dt);
    return 0;
}
