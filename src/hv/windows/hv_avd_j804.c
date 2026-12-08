/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * J804 (T8152, board_id 0x22) Apple Video Decoder (AVD / Kopsia / AppleAvd.sys)
 * EL2 Stage-2 pass-through, RO handoff page, and Gen3 DART TLBI HVC.
 *
 * Exposes the strictly disjoint Kopsia direct host-driven MMIO apertures
 * (dart-avd, PIODMA, AVDWRAPCTRL, ctrl) without overlapping dart-avd or
 * exposing Post-Office / M3 firmware memory, exposes PMGR2 PSD service #50
 * (0x303A13200) through the shared borealis_pmgr2_psd_hook in
 * hv_borealis_j804.c, and provides the Gen3 DART TLBI broadcast HVC on
 * aperture 0x200000300 for SIDs 0..2.
 */

#include "hv_avd_j804.h"
#include "adt.h"
#include "hv.h"
#include "hv_pmp_j804.h"
#include "hv_t8152.h"
#include "malloc.h"
#include "memory.h"
#include "smp.h"
#include "soc.h"
#include "string.h"
#include "utils.h"

#define J804_BOARD_ID 0x22

#define J804_AVD_DART_BASE     0x485020000UL
#define J804_AVD_DART_SIZE     0xC000UL
#define J804_AVD_PIODMA_BASE   0x485070000UL
#define J804_AVD_PIODMA_SIZE   0x4000UL
#define J804_AVD_WRAPCTRL_BASE 0x4850C0000UL
#define J804_AVD_WRAPCTRL_SIZE 0x4000UL
#define J804_AVD_CTRL_BASE     0x485100000UL
#define J804_AVD_CTRL_SIZE     0x10000UL
#define J804_AVD_PSD_PA        0x303A13200UL

#define J804_AVD_DMA_BASE 0x10000000000ULL
#define J804_AVD_DMA_SIZE 0x1000000000ULL

#define J804_AVD_SID_COUNT     3ULL
#define J804_AVD_TLBI_APERTURE 0x200000300UL
#define J804_DART_GEN3_ROUTE   0x4604UL

static bool avd_prepared;
static struct j804_avd_handoff avd_handoff;
static DECLARE_SPINLOCK(avd_tlbi_lock);

bool hv_avd_j804_ready(void)
{
    return avd_prepared;
}

static inline void avd_gen3_tlbi_broadcast(u64 lo, u64 hi)
{
    asm volatile("stp %0, %1, [%2]\n"
                 "dsb ish\n"
                 ".inst 0xd50881bf\n" /* tlbi vale1os, xzr */
                 "dsb osh\n"
                 :
                 : "r"(lo), "r"(hi), "r"(J804_AVD_TLBI_APERTURE)
                 : "memory");
}

bool hv_avd_j804_tlbi_hvc(u64 regs[4])
{
    if (regs[0] != HV_WINDOWS_AVD_TLBI_CALL)
        return false;

    s64 status = -1;
    if (!avd_prepared)
        goto out;

    /* regs[1] = sid (0..2) or 0xFFFF to invalidate all 3 AVD SIDs */
    u64 sid = regs[1];
    if (sid >= J804_AVD_SID_COUNT && sid != 0xFFFFULL) {
        status = -2;
        goto out;
    }

    spin_lock(&avd_tlbi_lock);
    dma_wmb();
    u64 route = (u64)(read32(J804_AVD_DART_BASE + J804_DART_GEN3_ROUTE) & 0xFU);
    if (sid == 0xFFFFULL) {
        for (u64 s = 0; s < J804_AVD_SID_COUNT; s++) {
            u64 lo = BIT(60) | (route << 56) | (s << 48);
            avd_gen3_tlbi_broadcast(lo, 0);
        }
    } else {
        u64 lo = BIT(60) | (route << 56) | (sid << 48);
        avd_gen3_tlbi_broadcast(lo, 0);
    }
    spin_unlock(&avd_tlbi_lock);
    status = 0;

out:
    regs[0] = HV_WINDOWS_AVD_TLBI_ACK;
    regs[1] = (u64)status;
    regs[2] = 0;
    regs[3] = 0;
    return true;
}

int hv_avd_j804_prepare(void)
{
    if (chip_id != T8152 || board_id != J804_BOARD_ID || !hv_t8152_policy_armed())
        return 0;
    if (avd_prepared)
        return 0;

    int avd_node = adt_path_offset(adt, "/arm-io/avd");
    int dart_node = adt_path_offset(adt, "/arm-io/dart-avd");
    if (avd_node < 0 || dart_node < 0)
        return 0;

    /* Ensure PMP is active (idempotent) for media PSD power/clock transitions. */
    (void)hv_pmp_j804_prepare();

    static const struct {
        u64 base;
        u64 size;
        const char *name;
    } regions[] = {
        {J804_AVD_DART_BASE, J804_AVD_DART_SIZE, "Borealis dart-avd (AVD)"},
        {J804_AVD_PIODMA_BASE, J804_AVD_PIODMA_SIZE, "Borealis AVD PIODMA"},
        {J804_AVD_WRAPCTRL_BASE, J804_AVD_WRAPCTRL_SIZE, "Borealis AVD WRAPCTRL"},
        {J804_AVD_CTRL_BASE, J804_AVD_CTRL_SIZE, "Borealis AVD ctrl"},
    };
    for (unsigned int i = 0; i < ARRAY_SIZE(regions); i++) {
        if (hv_t8152_borealis_mmio_allow(regions[i].base, regions[i].size, regions[i].name) < 0)
            return -1;
    }

    memset(&avd_handoff, 0, sizeof(avd_handoff));
    avd_handoff.magic = J804_AVD_HANDOFF_MAGIC;
    avd_handoff.version = J804_AVD_HANDOFF_VERSION;
    avd_handoff.chip_id = 0x8152u;
    avd_handoff.flags = J804_AVD_FLAG_DIRECT_HOST;
    avd_handoff.psd_pa = J804_AVD_PSD_PA;
    avd_handoff.dart_pa = J804_AVD_DART_BASE;
    avd_handoff.dart_size = (u32)J804_AVD_DART_SIZE;
    avd_handoff.ctrl_pa = J804_AVD_CTRL_BASE;
    avd_handoff.ctrl_size = (u32)J804_AVD_CTRL_SIZE;
    avd_handoff.wrapctrl_pa = J804_AVD_WRAPCTRL_BASE;
    avd_handoff.wrapctrl_size = (u32)J804_AVD_WRAPCTRL_SIZE;
    avd_handoff.piodma_pa = J804_AVD_PIODMA_BASE;
    avd_handoff.piodma_size = (u32)J804_AVD_PIODMA_SIZE;
    avd_handoff.dma_base = J804_AVD_DMA_BASE;
    avd_handoff.dma_size = J804_AVD_DMA_SIZE;
    avd_handoff.tlbi_hvc_call = HV_WINDOWS_AVD_TLBI_CALL;

    void *handoff_page = memalign(SZ_16K, HV_AVD_HANDOFF_SIZE);
    if (!handoff_page)
        return -1;
    memset(handoff_page, 0, HV_AVD_HANDOFF_SIZE);
    memcpy(handoff_page, &avd_handoff, sizeof(avd_handoff));
    dc_civac_range(handoff_page, HV_AVD_HANDOFF_SIZE);
    sysop("dsb sy");
    if (hv_t8152_allow(HV_AVD_HANDOFF_BASE, (u64)handoff_page, HV_AVD_HANDOFF_SIZE, true,
                       "Borealis AVD handoff page") < 0 ||
        hv_map_hw_ro(HV_AVD_HANDOFF_BASE, (u64)handoff_page, HV_AVD_HANDOFF_SIZE) < 0) {
        printf("HV: T8152 AVD: handoff RO mapping failed at 0x%lx\n", HV_AVD_HANDOFF_BASE);
        return -1;
    }

    avd_prepared = true;
    printf("HV: T8152 AVD: ready (handoff 0x%lx, ctrl 0x%lx, dart 0x%lx, psd 0x%lx)\n",
           HV_AVD_HANDOFF_BASE, avd_handoff.ctrl_pa, avd_handoff.dart_pa, avd_handoff.psd_pa);
    return 0;
}
