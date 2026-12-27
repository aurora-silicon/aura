/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "../build/build_cfg.h"

#include "adt.h"
#include "boot_options.h"
#include "chickens.h"
#include "dockchannel_uart.h"
#include "exception.h"
#include "firmware.h"
#include "midr.h"
#include "smp.h"
#include "sptm_virt.h"
#include "string.h"
#include "types.h"
#include "uart.h"
#include "utils.h"
#include "xnuboot.h"

/* start.S reads these fields before C runs */
_Static_assert(offsetof(struct boot_args, phys_base) == 16, "BOOTARGS_PHYS_BASE");
_Static_assert(offsetof(struct boot_args, mem_size) == 24, "BOOTARGS_MEM_SIZE");
_Static_assert(offsetof(struct boot_args, top_of_kernel_data) == 32, "BOOTARGS_TOP_OF_KDATA");

/* start.S moves the image only on these cores: the M3 part range, T8122 to T6031 */
_Static_assert(MIDR_PART_T8122_SAWTOOTH == 0x42, "MIDR_PART_M3_FIRST");
_Static_assert(MIDR_PART_T8122_EVEREST == 0x43 && MIDR_PART_T6030_SAWTOOTH == 0x44 &&
                   MIDR_PART_T6030_EVEREST == 0x45 && MIDR_PART_T6031_SAWTOOTH == 0x48,
               "M3 MIDR parts");
_Static_assert(MIDR_PART_T6031_EVEREST == 0x49, "MIDR_PART_M3_LAST");

extern u64 relocated_from;

u64 boot_args_addr;
struct boot_args cur_boot_args;
void *adt;

struct rela_entry {
    uint64_t off, type, addend;
};

void debug_putc(char c);
void aura_main(void);

extern char _bss_start[0];
extern char _bss_end[0];

#define R_AARCH64_RELATIVE 1027

void apply_rela(uint64_t base, struct rela_entry *rela_start, struct rela_entry *rela_end)
{
    struct rela_entry *e = rela_start;

    while (e < rela_end) {
        switch (e->type) {
            case R_AARCH64_RELATIVE:
                *(u64 *)(base + e->off) = base + e->addend;
                break;
            default:
                debug_putc('R');
                debug_putc('!');
                while (1)
                    ;
        }
        e++;
    }
}

/*
 * The packed relative relocations (SHT_RELR, aura-raw.ld). An even entry is the offset of a word
 * to relocate; an odd one is a bitmap whose bits 1 to 63 select, in order, which of the 63 words
 * from where the previous entry left off to relocate. Each word holds its link-time value, so the
 * base is added once: start.S calls this once, after the image has moved to where it runs. Like
 * apply_rela() it runs before the image is relocated, so it touches no globals.
 */
void apply_relr(uint64_t base, const uint64_t *relr_start, const uint64_t *relr_end)
{
    uint64_t *where = NULL;

    for (const uint64_t *e = relr_start; e < relr_end; e++) {
        if (!(*e & 1)) {
            where = (uint64_t *)(base + *e);
            *where++ += base;
            continue;
        }
        uint64_t *word = where;
        for (uint64_t bits = *e >> 1; bits; bits >>= 1, word++) {
            if (bits & 1)
                *word += base;
        }
        where += 63;
    }
}

extern uint32_t _v_sp0_sync[], _v_sp0_irq[], _v_sp0_fiq[], _v_sp0_serr[];
#ifdef SPTM_VIRT
extern uint32_t _v_lower_sync[]; /* nv2_asm.S */
#endif
void pan_fixup(void)
{
    if (supports_pan())
        return;

    /* Patch msr pan, #0 to nop */
    _v_sp0_sync[0] = 0xd503201f;
    _v_sp0_irq[0] = 0xd503201f;
    _v_sp0_fiq[0] = 0xd503201f;
    _v_sp0_serr[0] = 0xd503201f;
#ifdef SPTM_VIRT
    _v_lower_sync[0] = 0xd503201f;
#endif

    sysop("isb");
}

u64 boot_flags, mem_size_actual;
void dump_boot_args(struct boot_args *ba)
{
    if (ba->revision > 3) {
        printf("Unsupported boot_args revision %hu\n!", ba->revision);
    }

    printf("  revision:     %d\n", ba->revision);
    printf("  version:      %d\n", ba->version);
    printf("  virt_base:    0x%lx\n", ba->virt_base);
    printf("  phys_base:    0x%lx\n", ba->phys_base);
    printf("  mem_size:     0x%lx\n", ba->mem_size);
    printf("  top_of_kdata: 0x%lx\n", ba->top_of_kernel_data);
    printf("  video:\n");
    printf("    base:       0x%lx\n", ba->video.base);
    printf("    display:    0x%lx\n", ba->video.display);
    printf("    stride:     0x%lx\n", ba->video.stride);
    printf("    width:      %lu\n", ba->video.width);
    printf("    height:     %lu\n", ba->video.height);
    printf("    depth:      %lubpp\n", ba->video.depth & 0xff);
    printf("    density:    %lu\n", ba->video.depth >> 16);
    printf("  machine_type: %d\n", ba->machine_type);
    printf("  devtree:      %p\n", ba->devtree);
    printf("  devtree_size: 0x%x\n", ba->devtree_size);
    int node = adt_path_offset(adt, "/chosen");

    if (node < 0) {
        printf("ADT: no /chosen found\n");
        return;
    }

    /* This is called very early - before firmware information is initialized */
    u32 len;
    const char *p = adt_getprop(adt, node, "firmware-version", &len);
    if (!p) {
        printf("ADT: failed to find firmware-version\n");
        return;
    }

    uint16_t version = ba->revision;
    u32 iboot_min[IBOOT_VER_COMP] = {0};
    u32 iboot_version[IBOOT_VER_COMP] = {0};
    u32 iboot_ba_v1_max[IBOOT_VER_COMP] = {5539}; /* iOS 13 = 5540 */

    firmware_parse_version(p, iboot_version);
    if (firmware_iboot_in_range(iboot_min, iboot_ba_v1_max, iboot_version))
        version = 1;

    switch (version) {
        case 1:
            printf("  cmdline:      %s\n", ba->rv1.cmdline);
            printf("  boot_flags:   0x%lx\n", ba->rv1.boot_flags);
            printf("  mem_size_act: 0x%lx\n", ba->rv1.mem_size_actual);
            boot_flags = ba->rv1.boot_flags;
            mem_size_actual = ba->rv1.mem_size_actual;
            break;
        case 2:
            printf("  cmdline:      %s\n", ba->rv2.cmdline);
            printf("  boot_flags:   0x%lx\n", ba->rv2.boot_flags);
            printf("  mem_size_act: 0x%lx\n", ba->rv2.mem_size_actual);
            boot_flags = ba->rv2.boot_flags;
            mem_size_actual = ba->rv2.mem_size_actual;
            break;
        case 3:
        default:
            printf("  cmdline:      %s\n", ba->rv3.cmdline);
            printf("  boot_flags:   0x%lx\n", ba->rv3.boot_flags);
            printf("  mem_size_act: 0x%lx\n", ba->rv3.mem_size_actual);
            boot_flags = ba->rv3.boot_flags;
            mem_size_actual = ba->rv3.mem_size_actual;
            break;
    }
    if (!mem_size_actual) {
        if (chip_id == T8012) {
            int anode = adt_path_offset(adt, "/arm-io/mcc");

            /*
             * For T8012, compute mem_size_actual from the amount of memory channels
             * enabled as there are large amounts of reserved memory intended as
             * SSD cache. Cannot use dram-size, it may not exist in older firmwares.
             * /arm-io/mcc/dcs_num_channels is changed from 4 to 2 by iBoot on 1 GB RAM
             * models.
             */

            u32 dcs_num_channels = 0;
            if (anode > 0 && ADT_GETPROP(adt, anode, "dcs_num_channels", &dcs_num_channels) > 0)
                mem_size_actual = dcs_num_channels * 0x20000000;
            else
                mem_size_actual = 0x40000000;
        } else {
            u64 dram_base = ba->phys_base >= 0x10000000000ULL ? 0x10000000000ULL : 0x800000000ULL;
            int chosen = adt_path_offset(adt, "/chosen");
            if (chosen >= 0)
                ADT_GETPROP(adt, chosen, "dram-base", &dram_base);
            if (ba->phys_base >= dram_base)
                mem_size_actual = ALIGN_UP(ba->phys_base + ba->mem_size - dram_base, BIT(30));
            else
                mem_size_actual = ALIGN_UP(ba->mem_size, BIT(30));
        }
        printf("Correcting mem_size_actual to 0x%lx\n", mem_size_actual);
    }
}

extern void get_device_info(void);
void _start_c(void *boot_args, void *base)
{
    UNUSED(base);
    u32 cpu_id = 0;

    memset64(_bss_start, 0, _bss_end - _bss_start);
    smp_shared_init();
    boot_args_addr = (u64)boot_args;
    memcpy(&cur_boot_args, boot_args, sizeof(cur_boot_args));
    size_t command_capacity = cur_boot_args.revision == 1   ? CMDLINE_LENGTH_RV1
                              : cur_boot_args.revision == 2 ? CMDLINE_LENGTH_RV2
                                                            : CMDLINE_LENGTH_RV3;
    boot_options_init(cur_boot_args.rv3.cmdline, command_capacity);
#ifdef ESP_STAGE2
    boot_options_set_stage1(false);
#endif

    adt =
        (void *)(((u64)cur_boot_args.devtree) - cur_boot_args.virt_base + cur_boot_args.phys_base);

#ifndef BRINGUP
    int node = adt_path_offset(adt, "/cpus");
    if (node >= 0) {
        ADT_FOREACH_CHILD(adt, node)
        {
            const char *state = adt_getprop(adt, node, "state", NULL);
            if (!state)
                continue;
            if (strcmp(state, "running") == 0)
                if (ADT_GETPROP(adt, node, "cpu-id", &cpu_id) == sizeof(cpu_id))
                    break;
        }
    }
#endif

    if (in_el2())
        msr(TPIDR_EL2, cpu_id);
    else
        msr(TPIDR_EL1, cpu_id);

    int ret = uart_init();
    if (ret < 0) {
        debug_putc('!');
    }

    /* Use Dockchannel as a secondary UART for now and ignore failure */
    dockchannel_uart_init();

    uart_puts("Initializing");
    get_device_info();

    printf("CPU init (MIDR: 0x%lx smp_id:0x%x)...\n", mrs(MIDR_EL1), smp_id());
    init_cpu();
    printf("\n");

    printf("boot_args at %p\n", boot_args);
    if (relocated_from && relocated_from < (u64)_base)
        printf("aura moved itself from 0x%lx to %p, above the chainloaded image\n", relocated_from,
               _base);
    else if (relocated_from)
        printf("aura moved itself from 0x%lx to %p, the run base stage 1 gave it\n", relocated_from,
               _base);

    dump_boot_args(&cur_boot_args);
    printf("\n");

    exception_initialize();
    aura_main();
}

/* Secondary SMP core boot */
void _cpu_reset_c(void *stack)
{
    if (chip_id == T8152 && !is_boot_cpu()) {
        if (smp_secondary_prepare() < 0)
            while (1)
                sysop("wfe");
        init_cpu();
        exception_initialize();
        smp_secondary_entry();
        return;
    }
#ifdef SPTM_VIRT
    /* Under the virtualized SPTM a reset of any core (XNU's CPUSTART, idle power-down, sleep),
     * the boot core included, re-enters the guest through SPTM's reset vector. */
    if (sptm_virt_guest_live) {
        sptm_virt_crumb(1);
        init_cpu();
        sptm_virt_crumb(2);
        exception_initialize();
        sptm_virt_crumb(3);
        sptm_virt_cpu_reset();
    }
#endif
    /*
     * A secondary comes through here with its MMU off, so its console writes skip the
     * console lock and land in the middle of the boot CPU's "Starting CPU n..." line.
     * The boot CPU reports each start (and the MPIDR it saw) once the core checks in,
     * so secondaries stay off the console. Once the S2R mailbox is out, the OS owns
     * the UART and the display, so the boot CPU stays quiet too.
     */
    bool quiet = !is_boot_cpu() || smp_s2r_published();
    if (!quiet) {
        uart_puts("RVBAR entry on primary CPU");

        printf("\n  Stack base: %p\n", stack);
        printf("  MPIDR: 0x%lx\n", mrs(MPIDR_EL1));
    }
    init_cpu();
    if (!quiet)
        printf("  Running in EL%lu\n\n", mrs(CurrentEL) >> 2);

    exception_initialize();

    if (in_el3()) {
        smp_secondary_prep_el3();
        return;
    }

    if (!is_boot_cpu())
        smp_secondary_entry();
    else if (smp_s2r_published())
        smp_s2r_return_to_os();
    else
        aura_main();
}
