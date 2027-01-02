/**
 * Copyright (c) 2025, NTASP authors.
 *
 * Module Name:
 *     hv_vgic.c
 *
 * Abstract:
 *     The vGIC virtual device code for the m1n1 hypervisor.
 *
 * Environment:
 *     m1n1 in hypervisor mode.
 *
 * License:
 *     SPDX-License-Identifier: GPL-2.0-only AND (BSD-2-Clause-Patent OR MIT)
 *
 *     Design and portions inspired by the Linux KVM ARM vGIC driver (arch/arm64/kvm/vgic),
 *     Copyright (C) ARM Ltd. and Linux KVM contributors, licensed under GPL-2.0-only
 *     (see LICENSES/GPL-2.0-only.txt).
 */

#include "hv.h"
#include "aic.h"
#include "cpu_regs.h"
#include "heapblock.h"
#include "hv_aic_alias.h"
#include "hv_platform.h"
#include "hv_sdxc_t6050.h"
#include "hv_vgic.h"
#include "smp.h"
#include "soc.h"
#include "string.h"
#include "types.h"
#include "utils.h"

/*
 * Turn the AIC on the first time the guest asks for a device interrupt.
 *
 * The controller is off at this point: iBoot hands over with it clear and Mu's
 * ExitBootServices callback clears it again.  A GICD_ISENABLER write for an SPI
 * is the right trigger: SGIs and PPIs deliberately do not arm it.
 */
static bool hv_vgic_aic_armed = false;

static void hv_vgic_arm_device_delivery(u32 irq_num)
{
    /* Enable AIC2/3 globally once the guest unmasks its first device SPI. */
    if (hv_vgic_aic_armed || irq_num < 32 || !aic || aic->version < 2)
        return;

    hv_vgic_aic_armed = true;
    aic_set_enabled(true);
    printf("HV vGIC: guest enabled SPI %u; AIC master enable now %d "
           "(hcr 0x%lx on CPU %d)\n",
           irq_num, (int)aic_is_enabled(), mrs(HCR_EL2), (int)smp_id());
}

#define DIST_BASE_36_BIT   0xF00000000
#define REDIST_BASE_36_BIT 0xF10000000
#define DIST_BASE_42_BIT   0x5000000000
#define REDIST_BASE_42_BIT 0x5100000000

#ifndef ENABLE_VGIC_LOGGING
#define ENABLE_VGIC_LOGGING 0
#endif

#if ENABLE_VGIC_LOGGING
#define vgic_log(...) printf(__VA_ARGS__)
#else
#define vgic_log(...)                                                                              \
    do {                                                                                           \
    } while (0)
#endif

vgicv3_dist *distributor;
vgicv3_vcpu_redist *redistributors;
static u64 dist_base, redist_base;
static u16 num_cpus;
/* Guest GICR frames are dense, but Apple ADT CPU IDs can be sparse. */
static u8 redist_cpu_ids[MAX_CPUS];
/* ICC_IGRPEN1_EL1 is banked per PE, not distributor-global state. */
static u64 igrpen1[MAX_CPUS];
static u32 vgic_nr_lrs = 8;

/* W1C error-status register (GICD_STATUSR / GICR_STATUSR): bits [3:0] W1C, [31:4] RES0. */
static void vgic_rw_statusr(u32 *reg, u64 *val, bool write)
{
    if (write)
        *reg &= ~((u32)(*val) & 0xfU);
    else
        *val = *reg;
}

/*
 * Byte-addressable priority array (GICD_IPRIORITYR0..254 or GICR_IPRIORITYR0..7).
 * Honours sub-word offsets and access width (1 << width bytes) so single-byte
 * stores update only the addressed INTID without clobbering its neighbours.
 */
static void vgic_rw_priority(u8 *prio, size_t max_bytes, u32 offset, u64 *val, bool write,
                             int width)
{
    u32 nbytes = 1u << width;
    u64 out = 0;

    for (u32 i = 0; i < nbytes && (offset + i) < max_bytes; i++) {
        if (write)
            prio[offset + i] = (u8)(*val >> (8 * i));
        else
            out |= (u64)prio[offset + i] << (8 * i);
    }
    if (!write)
        *val = out;
}

/*
 * Atomic W1S/W1C bitmap register backed by a single word (IS/IC enable,
 * pending, active). Returns the mask of bits that changed on a write.
 */
static u32 vgic_rw_bitmap(u32 *word, u64 *val, bool write, bool is_set)
{
    if (!write) {
        *val = __atomic_load_n(word, __ATOMIC_RELAXED);
        return 0;
    }

    u32 mask = (u32)*val;
    if (is_set) {
        u32 prev = __atomic_fetch_or(word, mask, __ATOMIC_RELEASE);
        return mask & ~prev;
    }
    u32 prev = __atomic_fetch_and(word, ~mask, __ATOMIC_SEQ_CST);
    return mask & prev;
}

static bool handle_vgic_dist_access(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    u64 relative_addr = addr - dist_base;
    bool unimplemented_reg_accessed = false;

    /*
     * T8152: Mu (an AIC build) never touches the emulated GIC, so a guest write
     * here is an OS initialising it.  The guest OS then owns the GIC: trap-all
     * and the software CPU interface (hv_t8152_gic_claim; no-op elsewhere).
     */
    if (write)
        hv_t8152_gic_claim("guest write to the emulated distributor");

    switch (relative_addr) {
        case GIC_DIST_CTLR:
            if (write) {
                /* Keep RES0/RWP bits clear and DS (BIT(6)) / ARE (BIT(4)) forced on. */
                u32 v = (u32)(*val);
                v &= ~(GENMASK(30, 8) | BIT(5) | GENMASK(3, 2) | BIT(31));
                v |= BIT(6) | BIT(4);
                distributor->gicd_ctl_reg = v;
            } else {
                *val = distributor->gicd_ctl_reg;
            }
            goto done;
        case GIC_DIST_TYPER:
            if (!write)
                *val = distributor->gicd_type_reg;
            goto done;
        case GIC_DIST_TYPER2:
            if (!write)
                *val = distributor->gicd_type_reg_2;
            goto done;
        case GIC_DIST_IIDR:
            if (!write)
                *val = distributor->gicd_imp_id_reg;
            goto done;
        case GIC_DIST_STATUSR:
            vgic_rw_statusr(&distributor->gicd_err_sts, val, write);
            goto done;
        case GIC_DIST_SETSPI_NSR:
        case GIC_DIST_CLRSPI_NSR:
        case GIC_DIST_CLRSPI_SR:
        case GIC_DIST_SETSPI_SR:
        case GIC_DIST_SGIR:
            if (!write)
                *val = 0;
            goto done;
        case 0xffe8: /* GICD_PIDR2 (ArchRev = 3 for GICv3, JEDEC bit set) */
            if (!write)
                *val = 0x3b;
            goto done;
        case GIC_DIST_IROUTER32 ...(GIC_DIST_IROUTER1019 + 4): {
            u32 reg_num = (u32)((relative_addr - GIC_DIST_IROUTER32) / 8);
            u64 cur_val = __atomic_load_n(&distributor->gicd_interrupt_router_regs[reg_num],
                                          __ATOMIC_ACQUIRE);
            if (!write) {
                if (width == 2)
                    *val = (relative_addr & 4) ? (cur_val >> 32) : (cur_val & 0xffffffffULL);
                else
                    *val = cur_val;
                goto done;
            }

            u32 intid = reg_num + 32;
            u64 new_val;
            if (width == 2) {
                if (relative_addr & 4)
                    new_val = (cur_val & 0xffffffffULL) | ((*val & 0xffffffffULL) << 32);
                else
                    new_val = (cur_val & ~0xffffffffULL) | (*val & 0xffffffffULL);
            } else {
                new_val = *val;
            }
            __atomic_store_n(&distributor->gicd_interrupt_router_regs[reg_num], new_val,
                             __ATOMIC_SEQ_CST);

            u64 mpidr = (u64)MPIDR_AFF0(new_val) | ((u64)MPIDR_AFF1(new_val) << 8) |
                        ((u64)MPIDR_AFF2(new_val) << 16) | ((u64)MPIDR_AFF3(new_val) << 32);
            int cpu_num = smp_get_id(mpidr);
            if (cpu_num < 0)
                cpu_num = boot_cpu_idx;

            if (aic && aic->version == 1 && hv_windows_nested_el2_enabled()) {
                if (hv_aic_alias_is_owned(intid))
                    aic_set_affinity((int)hv_aic_alias_to_physical(intid), cpu_num);
            } else {
                aic_set_affinity((int)hv_aic_alias_to_physical(intid), cpu_num);
            }
            if (new_val != cur_val)
                hv_gic_spi_reroute(intid);
            goto done;
        }
        default:
            break;
    }

    if (relative_addr >= GIC_DIST_IGROUPR0 && relative_addr <= GIC_DIST_IGROUPR31) {
        u32 reg_num = (u32)((relative_addr - GIC_DIST_IGROUPR0) / 4);
        if (write)
            distributor->gicd_interrupt_group_regs[reg_num] = (u32)*val;
        else
            *val = distributor->gicd_interrupt_group_regs[reg_num];
    } else if (relative_addr >= GIC_DIST_ISENABLER0 && relative_addr <= GIC_DIST_ISENABLER31) {
        u32 reg_num = (u32)((relative_addr - GIC_DIST_ISENABLER0) / 4);
        if (!write) {
            *val = __atomic_load_n(&distributor->gicd_interrupt_set_enable_regs[reg_num],
                                   __ATOMIC_RELAXED);
        } else if (reg_num != 0) {
            /* Publish GICD_ISENABLER before unmasking the physical AIC line. */
            u32 newly_enabled = vgic_rw_bitmap(
                &distributor->gicd_interrupt_set_enable_regs[reg_num], val, true, true);
            while (newly_enabled) {
                u32 bit = (u32)__builtin_ctz(newly_enabled);
                newly_enabled &= newly_enabled - 1;
                u32 irq_num = 32 * reg_num + bit;
                if (hv_aic_alias_is_owned(irq_num)) {
                    u32 phys = hv_aic_alias_to_physical(irq_num);
                    if (aic && aic->version == 1 && phys < aic->nr_irq &&
                        read32(aic->base + aic->regs.tgt_cpu + phys * 4) == 0)
                        aic_set_affinity((int)phys, boot_cpu_idx);
                    aic_set_mask((int)phys, false);
                    hv_t6050_pcie_msi_set_mask(irq_num, false);
                    hv_vgic_arm_device_delivery(irq_num);
                }
            }
        }
    } else if (relative_addr >= GIC_DIST_ICENABLER0 && relative_addr <= GIC_DIST_ICENABLER31) {
        u32 reg_num = (u32)((relative_addr - GIC_DIST_ICENABLER0) / 4);
        if (!write) {
            *val = __atomic_load_n(&distributor->gicd_interrupt_set_enable_regs[reg_num],
                                   __ATOMIC_RELAXED);
        } else if (reg_num != 0) {
            /* Publish GICD_ICENABLER before masking the physical AIC line. */
            u32 newly_disabled = vgic_rw_bitmap(
                &distributor->gicd_interrupt_set_enable_regs[reg_num], val, true, false);
            while (newly_disabled) {
                u32 bit = (u32)__builtin_ctz(newly_disabled);
                newly_disabled &= newly_disabled - 1;
                u32 irq_num = 32 * reg_num + bit;
                if (hv_aic_alias_is_owned(irq_num)) {
                    aic_set_mask((int)hv_aic_alias_to_physical(irq_num), true);
                    hv_t6050_pcie_msi_set_mask(irq_num, true);
                }
                hv_gic_spi_disable(irq_num);
            }
        }
    } else if ((relative_addr >= GIC_DIST_ISPENDR0 && relative_addr <= GIC_DIST_ISPENDR31) ||
               (relative_addr >= GIC_DIST_ICPENDR0 && relative_addr <= GIC_DIST_ICPENDR31)) {
        bool is_set = relative_addr <= GIC_DIST_ISPENDR31;
        u32 reg_num = (u32)((relative_addr - (is_set ? GIC_DIST_ISPENDR0 : GIC_DIST_ICPENDR0)) / 4);
        if (!write || reg_num != 0)
            vgic_rw_bitmap(&distributor->gicd_interrupt_set_pending_regs[reg_num], val, write,
                           is_set);
    } else if ((relative_addr >= GIC_DIST_ISACTIVER0 && relative_addr <= GIC_DIST_ISACTIVER31) ||
               (relative_addr >= GIC_DIST_ICACTIVER0 && relative_addr <= GIC_DIST_ICACTIVER31)) {
        bool is_set = relative_addr <= GIC_DIST_ISACTIVER31;
        u32 reg_num =
            (u32)((relative_addr - (is_set ? GIC_DIST_ISACTIVER0 : GIC_DIST_ICACTIVER0)) / 4);
        if (!write || reg_num != 0) {
            vgic_rw_bitmap(&distributor->gicd_interrupt_set_active_regs[reg_num], val, write,
                           is_set);
            if (write && !is_set) {
                u32 clear_mask = (u32)*val;
                while (clear_mask) {
                    u32 bit = (u32)__builtin_ctz(clear_mask);
                    clear_mask &= clear_mask - 1;
                    hv_t8152_gic_deactivate_hw(32 * reg_num + bit);
                }
            }
        }
    } else if (relative_addr >= GIC_DIST_IPRIORITYR0 &&
               relative_addr <
                   GIC_DIST_IPRIORITYR0 + sizeof(distributor->gicd_interrupt_priority_regs)) {
        vgic_rw_priority((u8 *)distributor->gicd_interrupt_priority_regs,
                         sizeof(distributor->gicd_interrupt_priority_regs),
                         (u32)(relative_addr - GIC_DIST_IPRIORITYR0), val, write, width);
    } else if (relative_addr >= GIC_DIST_ITARGETSR0 && relative_addr <= GIC_DIST_ITARGETSR254) {
        if (!write)
            *val = 0;
    } else if (relative_addr >= GIC_DIST_ICFGR0 && relative_addr <= GIC_DIST_ICFGR63) {
        u32 reg_num = (u32)((relative_addr - GIC_DIST_ICFGR0) / 4);
        if (write)
            distributor->gicd_interrupt_config_regs[reg_num] = (u32)*val;
        else
            *val = distributor->gicd_interrupt_config_regs[reg_num];
    } else {
        if (!write)
            *val = 0;
        unimplemented_reg_accessed = true;
    }

done:
    vgic_log("HV vGIC DEBUG [INFO] [Distributor]: 0x%llx = 0x%llx [%s]%s\n", relative_addr, *val,
             write ? "Written" : "Read", unimplemented_reg_accessed ? "[Unimplemented]" : "");
    (void)unimplemented_reg_accessed;
    return true;
}

u32 hv_vgic3_redist_enabled0(int cpu)
{
    if (redistributors == NULL || cpu < 0 || cpu >= MAX_CPUS)
        return 0;
    return __atomic_load_n(&redistributors[cpu].sgi_region.gicr_isenabler0, __ATOMIC_RELAXED);
}

u32 hv_vgic3_dist_enabled_spis(u32 *first, u32 max)
{
    u32 count = 0;

    if (distributor == NULL)
        return 0;
    for (u32 reg = 1; reg < 32; reg++) {
        u32 word =
            __atomic_load_n(&distributor->gicd_interrupt_set_enable_regs[reg], __ATOMIC_RELAXED);
        while (word) {
            u32 bit = (u32)__builtin_ctz(word);
            word &= word - 1;
            if (count < max)
                first[count] = reg * 32 + bit;
            count++;
        }
    }
    return count;
}

bool hv_vgic3_spi_enabled(u32 intid)
{
    if (distributor == NULL || intid < 32 || intid >= 1020)
        return false;
    u32 word =
        __atomic_load_n(&distributor->gicd_interrupt_set_enable_regs[intid / 32], __ATOMIC_ACQUIRE);
    return (word & BIT(intid % 32)) != 0;
}

u64 hv_vgic3_spi_route(u32 intid)
{
    if (distributor == NULL || intid < 32 || intid >= 1020)
        return 0;
    return __atomic_load_n(&distributor->gicd_interrupt_router_regs[intid - 32], __ATOMIC_ACQUIRE);
}

static bool handle_vgic_redist_access(struct exc_info *ctx, u64 addr, u64 *val, bool write,
                                      int width)
{
    UNUSED(ctx);
    u64 frame_offset = addr - redist_base;
    u16 frame = (u16)(frame_offset / 0x20000);
    if (frame >= num_cpus)
        return false;

    u8 cpu_num = redist_cpu_ids[frame];
    if (cpu_num >= MAX_CPUS)
        return false;

    u64 relative_addr = frame_offset % 0x20000;
    bool unimplemented_reg_accessed = false;
    vgicv3_redistributor_rd_region_t *rd = &redistributors[cpu_num].rd_region;
    vgicv3_redistributor_sgi_region_t *sgi = &redistributors[cpu_num].sgi_region;

    /* T8152: as for the distributor (GICR_WAKER is written before a CPU interface is used). */
    if (write)
        hv_t8152_gic_claim("guest write to an emulated redistributor");

    switch (relative_addr) {
        /* RD region */
        case GIC_REDIST_CTLR:
            if (write) {
                /* Discard RES0, DPG1S (BIT(26)), and RWP (BIT(31)); keep RO BIT(2)|BIT(1). */
                u32 v = (u32)(*val);
                v &= ~(GENMASK(30, 27) | BIT(26) | GENMASK(23, 4) | BIT(31));
                v |= BIT(2) | BIT(1);
                rd->gicr_ctl_reg = v;
            } else {
                *val = rd->gicr_ctl_reg;
            }
            break;
        case GIC_REDIST_IIDR:
            if (!write)
                *val = rd->gicr_iidr;
            break;
        case GIC_REDIST_TYPER:
            if (!write)
                *val = rd->gicr_type_reg;
            break;
        case GIC_REDIST_TYPER + 4:
            if (!write)
                *val = rd->gicr_type_reg >> 32;
            break;
        case 0xffe8: /* GICR_PIDR2 (ArchRev = 3 for GICv3, JEDEC bit set) */
            if (!write)
                *val = 0x3b;
            break;
        case GIC_REDIST_STATUSR:
            vgic_rw_statusr(&rd->gicr_status_reg, val, write);
            break;
        case GIC_REDIST_WAKER:
            if (write) {
                /* Bit 1 is RW ProcessorSleep; bit 2 is RO ChildrenAsleep (mirrors bit 1). */
                rd->gicr_wake_reg = (*val & BIT(1)) ? (BIT(2) | BIT(1)) : 0;
            } else {
                *val = rd->gicr_wake_reg;
            }
            break;
        case GIC_REDIST_MPAMIDR:
            if (!write)
                *val = rd->gicr_mpamidr;
            break;
        case GIC_REDIST_PARTIDR:
            if (write)
                rd->gicr_partidr = (u32)*val;
            else
                *val = rd->gicr_partidr;
            break;
        case GIC_REDIST_PROPBASER:
            if (write)
                rd->gicr_propbaser = *val;
            else
                *val = rd->gicr_propbaser;
            break;
        case GIC_REDIST_PENDBASER:
            if (write)
                rd->gicr_pendbaser = *val;
            else
                *val = rd->gicr_pendbaser;
            break;
        case GIC_REDIST_SETLPIR:
        case GIC_REDIST_CLRLPIR:
        case GIC_REDIST_INVLPIR:
        case GIC_REDIST_INVALLR:
        case GIC_REDIST_SYNCR:
            if (!write)
                *val = 0;
            unimplemented_reg_accessed = write;
            break;

        /* SGI/PPI region */
        case GIC_REDIST_IGROUPR0:
            if (write)
                sgi->gicr_igroupr0 = (u32)*val;
            else
                *val = sgi->gicr_igroupr0;
            break;
        case GIC_REDIST_ISENABLER0:
            if (write)
                __atomic_fetch_or(&sgi->gicr_isenabler0, (u32)*val, __ATOMIC_RELAXED);
            else
                *val = __atomic_load_n(&sgi->gicr_isenabler0, __ATOMIC_RELAXED);
            break;
        case GIC_REDIST_ICENABLER0:
            if (write)
                __atomic_fetch_and(&sgi->gicr_isenabler0, ~(u32)*val, __ATOMIC_RELAXED);
            else
                *val = __atomic_load_n(&sgi->gicr_isenabler0, __ATOMIC_RELAXED);
            break;
        case GIC_REDIST_ISPENDR0:
        case GIC_REDIST_ICPENDR0:
            vgic_rw_bitmap(&sgi->gicr_ispendr0, val, write, relative_addr == GIC_REDIST_ISPENDR0);
            break;
        case GIC_REDIST_ISACTIVER0:
        case GIC_REDIST_ICACTIVER0:
            vgic_rw_bitmap(&sgi->gicr_isactiver0, val, write,
                           relative_addr == GIC_REDIST_ISACTIVER0);
            break;
        case GIC_REDIST_IPRIORITYR0 ... GIC_REDIST_IPRIORITYR7 + 3:
            vgic_rw_priority(sgi->gicr_ipriority_reg, sizeof(sgi->gicr_ipriority_reg),
                             (u32)(relative_addr - GIC_REDIST_IPRIORITYR0), val, write, width);
            break;
        case GIC_REDIST_ICFGR0:
            if (write)
                sgi->gicr_icfgr0 = (u32)*val;
            else
                *val = sgi->gicr_icfgr0;
            break;
        case GIC_REDIST_ICFGR1:
            if (write)
                sgi->gicr_icfgr1 = (u32)*val;
            else
                *val = sgi->gicr_icfgr1;
            break;
        case GIC_REDIST_IGRPMODR0:
            if (write)
                sgi->gicr_igrpmodr0 = (u32)*val;
            else
                *val = sgi->gicr_igrpmodr0;
            break;
        case GIC_REDIST_NSACR:
            if (write)
                sgi->gicr_nsacr = (u32)*val;
            else
                *val = sgi->gicr_nsacr;
            break;
        default:
            if (!write)
                *val = 0;
            unimplemented_reg_accessed = true;
            break;
    }

    vgic_log("HV vGIC DEBUG [INFO] [Redistributor]: 0x%llx = 0x%llx [%s]%s\n", relative_addr, *val,
             write ? "Written" : "Read", unimplemented_reg_accessed ? "[Unimplemented]" : "");
    (void)unimplemented_reg_accessed;
    return true;
}

void hv_vgicv3_init_dist_registers(void)
{
    memset(distributor, 0, sizeof(vgicv3_dist));
    distributor->gicd_ctl_reg = (BIT(6) | BIT(4) | BIT(1) | BIT(0));
    /*
     * T8103 (AIC1, nr_irq = 896) exposes its 32-vector apcie0 hardware MSI bank
     * at AIC1 lines [704, 736). In bare-metal EL1 mode, size the carrier GICD
     * to ITLinesNumber = 20 (32 * 21 = 672, covering ANS2 590 and SPI3 336/617)
     * so HalExt's deferred handoff grafts [672, 704) + MSI [704, 736) + [736, 896)
     * cleanly. In nested EL2 (Hyper-V GICv3) mode, expose the full 1024-line
     * distributor (ITLinesNumber = 31) so USB (777/857) and GICv2m work natively.
     */
    u32 it_lines = (chip_id == T8103 && !hv_windows_nested_el2_enabled()) ? 20u : 31u;
    distributor->gicd_type_reg = (BIT(22) | BIT(21) | BIT(20) | BIT(19) | BIT(17) | it_lines);
    distributor->gicd_imp_id_reg = (BIT(10) | BIT(5) | BIT(4) | BIT(3) | BIT(1) | BIT(0));
    distributor->gicd_type_reg_2 = 0;
    distributor->gicd_err_sts = 0;
}

void hv_vgic3_set_it_lines(u32 it_lines)
{
    if (distributor)
        distributor->gicd_type_reg = (distributor->gicd_type_reg & ~0x1fu) | (it_lines & 0x1fu);
}

void hv_vgicv3_assign_redist_affinity_value(u16 cpu_num, bool last_cpu)
{
    uint64_t mpidr_val = smp_get_mpidr(cpu_num);
    u32 cpu_affinity_value =
        (((mpidr_val >> 16) & 0xFF) << 16) | (((mpidr_val >> 8) & 0xFF) << 8) | (mpidr_val & 0xFF);
    uint64_t gicr_typer =
        ((uint64_t)cpu_affinity_value << 32) | ((uint64_t)cpu_num << 8) | BIT(5) | BIT(3) | BIT(0);
    if (last_cpu)
        gicr_typer |= BIT(4);
    redistributors[cpu_num].rd_region.gicr_type_reg = gicr_typer;
}

static u16 hv_vgic_live_cpu_count(void)
{
    u16 live = 0;

    for (u16 cpu = 0; cpu < MAX_CPUS; cpu++)
        if (cpu == (u16)boot_cpu_idx || smp_is_alive(cpu))
            live++;

    return live;
}

void hv_vgicv3_init_redist_registers(void)
{
    u16 frame = 0;

    memset(redistributors, 0, sizeof(vgicv3_vcpu_redist) * MAX_CPUS);
    memset(redist_cpu_ids, 0xff, sizeof(redist_cpu_ids));
    for (u16 cpu = 0; cpu < MAX_CPUS; cpu++) {
        /* The boot CPU never sets the secondary spin-table alive flag. */
        if (cpu != (u16)boot_cpu_idx && !smp_is_alive(cpu))
            continue;
        if (frame >= num_cpus)
            panic("HV vGIC: active CPU count exceeds ADT CPU count\n");

        redist_cpu_ids[frame] = (u8)cpu;
        redistributors[cpu].rd_region.gicr_ctl_reg = (BIT(2) | BIT(1));
        redistributors[cpu].rd_region.gicr_iidr =
            (BIT(10) | BIT(5) | BIT(4) | BIT(3) | BIT(1) | BIT(0));
        hv_vgicv3_assign_redist_affinity_value(cpu, frame + 1 == num_cpus);
        redistributors[cpu].rd_region.gicr_status_reg = 0;
        redistributors[cpu].rd_region.gicr_wake_reg = (BIT(2) | BIT(1));
        frame++;
    }
    if (frame != num_cpus)
        printf("HV vGIC: %u redistributors for %u ADT CPUs -- %u core(s) never started\n", frame,
               num_cpus, num_cpus - frame);
}

u8 hv_vgic3_get_priority_cpu(int cpu, u64 intd)
{
    if (intd <= 31)
        return redistributors[cpu].sgi_region.gicr_ipriority_reg[intd];
    if (intd > 1019)
        return 0;
    return ((const u8 *)distributor->gicd_interrupt_priority_regs)[intd];
}

u8 hv_vgic3_get_priority(u64 intd)
{
    return hv_vgic3_get_priority_cpu(smp_id(), intd);
}

u16 hv_vgic3_num_cpus(void)
{
    return num_cpus;
}

int hv_vgic3_cpu_for_frame(u16 frame)
{
    if (frame >= num_cpus || redist_cpu_ids[frame] >= MAX_CPUS)
        return -1;
    return redist_cpu_ids[frame];
}

u32 hv_vgic3_num_lrs(void)
{
    return vgic_nr_lrs;
}

u64 hv_vgic3_read_lr(u32 lr_num)
{
    switch (lr_num) {
        case 0:
            return mrs(ICH_LR0_EL2);
        case 1:
            return mrs(ICH_LR1_EL2);
        case 2:
            return mrs(ICH_LR2_EL2);
        case 3:
            return mrs(ICH_LR3_EL2);
        case 4:
            return mrs(ICH_LR4_EL2);
        case 5:
            return mrs(ICH_LR5_EL2);
        case 6:
            return mrs(ICH_LR6_EL2);
        case 7:
            return mrs(ICH_LR7_EL2);
    }
    return 0;
}

void hv_vgic3_write_lr(u32 lr_num, u64 lr_val)
{
    switch (lr_num) {
        case 0:
            msr(ICH_LR0_EL2, lr_val);
            break;
        case 1:
            msr(ICH_LR1_EL2, lr_val);
            break;
        case 2:
            msr(ICH_LR2_EL2, lr_val);
            break;
        case 3:
            msr(ICH_LR3_EL2, lr_val);
            break;
        case 4:
            msr(ICH_LR4_EL2, lr_val);
            break;
        case 5:
            msr(ICH_LR5_EL2, lr_val);
            break;
        case 6:
            msr(ICH_LR6_EL2, lr_val);
            break;
        case 7:
            msr(ICH_LR7_EL2, lr_val);
            break;
    }
    sysop("isb");
}

void hv_vgic3_set_igrpen1(u64 reg)
{
    igrpen1[smp_id()] = reg;
    if (reg == 0) {
        for (int lr = 0; lr < (int)vgic_nr_lrs; lr++)
            hv_vgic3_write_lr(lr, 0);
    }
}

u64 hv_vgic3_get_igrpen1(void)
{
    return igrpen1[smp_id()];
}

#define V2M_BASE_T6031     0x00000000FFFFF000UL
#define V2M_SPI_BASE_T6031 136U
/* T6030 error-handler uses AIC lines 135/137/139/141; [142..235] is free.
 * T6040/T6041 also map apcie0 MSI vectors 0..15 onto SPIs 144..159. */
#define V2M_SPI_BASE_T6030 144U
/* T8132 maps apcie MSI vectors 0..15 (AIC 1506..1521) onto SPIs 160..175. */
#define V2M_SPI_BASE_T8132  160U
/* J714s/T6050 live ADT has zero AIC3 lines in [205..255]; 208..239 is 16-aligned and < 256. */
#define V2M_SPI_BASE_T6050  208U
#define V2M_SPI_COUNT_T6031 16U
#define V2M_SPI_COUNT_T6050 32U

static u32 v2m_spi_base(void)
{
    if (chip_id == T8132)
        return V2M_SPI_BASE_T8132;
    if (chip_id == T6050)
        return V2M_SPI_BASE_T6050;
    if (chip_id == T6030 || chip_id == T6040 || chip_id == T6041)
        return V2M_SPI_BASE_T6030;
    return V2M_SPI_BASE_T6031;
}

static u32 v2m_spi_count(void)
{
    return (chip_id == T6050) ? V2M_SPI_COUNT_T6050 : V2M_SPI_COUNT_T6031;
}

extern void hv_gic_cpuif_set_pending(u32 intid);

static bool handle_vgic_v2m_access(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    UNUSED(width);
    u64 off = addr - V2M_BASE_T6031;
    u32 spi_base = v2m_spi_base();
    u32 spi_count = v2m_spi_count();

    if (write) {
        if (off == 0x040) {
            /* MSI_SETSPI_NS: software trigger for SPI in [SPIBase, SPIBase + SPICount). */
            u32 intid = (u32)(*val & 0x3ffU);
            if (intid >= spi_base && intid < spi_base + spi_count &&
                hv_vgic3_spi_enabled(intid)) {
                hv_gic_cpuif_set_pending(intid);
            }
        }
        return true;
    }

    switch (off) {
        case 0x008: /* MSI_TYPER: [25:16]=BaseSPI, [9:0]=NumSPIs */
            *val = ((u64)spi_base << 16) | (u64)spi_count;
            break;
        case 0xFCC: /* MSI_IIDR: Implementer=0x43B (ARM Ltd) */
            *val = 0x0000043BULL;
            break;
        case 0xFE0: /* PIDR0 */
            *val = 0x90ULL;
            break;
        case 0xFE4: /* PIDR1 */
            *val = 0xB4ULL;
            break;
        case 0xFE8: /* PIDR2 (ArchRev=3) */
            *val = 0x3BULL;
            break;
        case 0xFF0: /* CIDR0 */
            *val = 0x0DULL;
            break;
        case 0xFF4: /* CIDR1 */
            *val = 0xF0ULL;
            break;
        case 0xFF8: /* CIDR2 */
            *val = 0x05ULL;
            break;
        case 0xFFC: /* CIDR3 */
            *val = 0xB1ULL;
            break;
        default:
            *val = 0;
            break;
    }
    return true;
}

void hv_vgicv3_init(void)
{
    hv_dbg_printf("HV vGIC DEBUG: start\n");
    /*
     * Native-AIC builds instantiate GICD/GICR only as a firmware startup and
     * topology carrier.  They deliberately never enable or consume ICH list
     * registers, so probing ICH_VTR_EL2 is both unnecessary and invalid on M5.
     */
    vgic_nr_lrs = 8;
    hv_dbg_printf("HV vGIC DEBUG: native-AIC carrier-only mode (no ICH probe)\n");
    hv_dbg_printf("HV vGIC DEBUG: %u list registers implemented\n", vgic_nr_lrs);

    switch (chip_id) {
        case T8103:
        case T8112:
        case T6000:
        case T6002:
        case T8122:
        case T6030:
        case T6031:
        case T6034:
        case T8140:
        case T8142:
        case T8152:
            /*
             * 36-bit GIC bases (0xF00000000 / 0xF10000000) matching Mu
             * FamilyPkg PCDs for T810X, T811X, T600X (M1 Pro), T6002, T8122, T6030,
             * T6031/T6034, T8140, T8142, and T8152.
             */
            dist_base = DIST_BASE_36_BIT;
            redist_base = REDIST_BASE_36_BIT;
            break;
        case T6001:
        case T6020:
        case T6021:
        case T6022:
        case T6032:
        case T8132:
        case T6040:
        case T6041:
        case T6050:
        case T6051:
            /*
             * 42-bit GIC bases (0x5000000000 / 0x5100000000) matching Mu
             * FamilyPkg PCDs for T6001 (atc-phy2 occupies 0xF00000000), T602X/T6022,
             * T6032 (M3 Ultra), T8132/T6040/T6041, and T6050/T6051.
             */
            dist_base = DIST_BASE_42_BIT;
            redist_base = REDIST_BASE_42_BIT;
            break;
        default:
            printf("HV vGIC: unsupported chip_id 0x%x, not initializing vGIC\n", chip_id);
            return;
    }

    /*
     * Always size redistributors to the live online CPU count (boot CPU +
     * started secondaries) across every SoC. Using smp_cpu_count() omits the
     * boot CPU on non-T8152 chips and panics in hv_vgicv3_init_redist_registers(),
     * while hardcoded counts break binned or partially-started dies.
     */
    num_cpus = hv_vgic_live_cpu_count();
    printf("HV vGIC: sizing carrier to %u live CPUs\n", num_cpus);

    hv_dbg_printf("HV vGIC DEBUG: setting up distributor\n");
    distributor = heapblock_alloc(sizeof(vgicv3_dist));
    hv_vgicv3_init_dist_registers();
    hv_dbg_printf("HV vGIC DEBUG: mapping startup-carrier distributor into guest space\n");
    hv_map_hook(dist_base, handle_vgic_dist_access, 0x10000);

    hv_dbg_printf("HV vGIC DEBUG: setting up redistributors\n");
    /* State is indexed by sparse physical CPU ID; guest frames stay dense. */
    redistributors = heapblock_alloc(sizeof(vgicv3_vcpu_redist) * MAX_CPUS);
    hv_vgicv3_init_redist_registers();
    hv_dbg_printf("HV vGIC DEBUG: mapping startup-carrier redistributors into guest space\n");
    hv_map_hook(redist_base, handle_vgic_redist_access, ((0x20000) * num_cpus));

    if (chip_id == T6030 || chip_id == T6031 || chip_id == T6034 || chip_id == T6050 ||
        chip_id == T8132 || chip_id == T6040 || chip_id == T6041 || chip_id == T8152 ||
        (chip_id == T8103 && hv_windows_nested_el2_enabled())) {
#ifndef RELEASE
        u32 spi_base = v2m_spi_base();
        u32 spi_count = v2m_spi_count();
        hv_dbg_printf("HV vGIC DEBUG: mapping GICv2m MSI frame at 0x%lx (SPIs %u..%u)\n",
                      V2M_BASE_T6031, spi_base, spi_base + spi_count - 1);
#endif
        hv_map_hook(V2M_BASE_T6031, handle_vgic_v2m_access, 0x1000);
    }
}
