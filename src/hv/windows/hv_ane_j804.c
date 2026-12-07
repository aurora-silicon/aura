/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * J804 (T8152, board_id 0x22) Apple Neural Engine (H18 / AppleAne / ACPI\AURA815A)
 * EL2 Stage-2 pass-through, counted post-office mailbox alias, RO handoff page,
 * and Gen3 DART SID 0 TLBI HVC across all four ANE DARTs.
 *
 * Security invariants:
 *   - Only SID 0 is invalidated via HVC; Exclave SIDs 1..7 on dart-ane are untouched.
 *   - ANE MMIO is carved into exact non-overlapping sub-apertures clear of
 *     pmgr-child (0x4199b4000+) and ane-exclave-proxy (0x459c00000).
 *   - ANE __TEXT is denied from Stage-2 (DART-only RO) and hashed in EL2;
 *     __DATA is admitted RW for pristine cold-restart snapshots.
 *   - Shared PMGR2 PSD (services 30..31) and classic PMGR registers
 *     (ANE0_SYS +0x9e0, ANE0_CPU/TDBASE/MPM 0x30070c000+0x00/20/40) are gated
 *     strictly through hooks in hv_borealis_j804.c.
 */

#include "hv_ane_j804.h"
#include "adt.h"
#include "exception.h"
#include "hv.h"
#include "hv_aic_alias.h"
#include "hv_pmp_j804.h"
#include "hv_t8152.h"
#include "malloc.h"
#include "memory.h"
#include "smp.h"
#include "soc.h"
#include "string.h"
#include "utils.h"

#define J804_BOARD_ID 0x22

#define J804_ANE_ENGINE_BASE 0x418000000UL
#define J804_ANE_BRIDGE_SIZE 0x8000UL
#define J804_ANE_RVBAR_BASE  0x419050000UL
#define J804_ANE_RVBAR_SIZE  0x4000UL
#define J804_ANE_ASC_BASE    0x419600000UL
#define J804_ANE_ASC_SIZE    0x74000UL
#define J804_ANE_DART0_BASE  0x419800000UL
#define J804_ANE_DART1_BASE  0x419820000UL
#define J804_ANE_DART2_BASE  0x419840000UL
#define J804_ANE_DART3_BASE  0x419860000UL
#define J804_ANE_DART_SIZE   0xC000UL
#define J804_ANE_DAPF_BASE   0x419810000UL
#define J804_ANE_DAPF_SIZE   0x4000UL
#define J804_ANE_CTRL_BASE   0x419880000UL
#define J804_ANE_CTRL_SIZE   0x34000UL /* scratch (+0x18a0024), doorbell (+0x18a4000), irq (+0x18ac000/0x18b0000) */
#define J804_ANE_TELEM_BASE  0x41996C000UL
#define J804_ANE_TELEM_SIZE  0x4000UL

#define J804_POSTOFFICE_PAGE 0x316020000UL
#define J804_ANE_MBOX_OFF    0xC00UL /* msgbox-mailbox-num = 12 */
#define J804_ANE_MBOX_SIZE   0x80UL

#define J804_ANE_PSD_PA      0x303A11E00UL
#define J804_ANE_PMGR0_PA    0x300700000UL
#define J804_ANE_PMGR_SUB_PA 0x30070C000UL

#define J804_ANE_TLBI_APERTURE 0x200000000UL /* tlbi-aperture-offset = 0 */
#define J804_DART_GEN3_ROUTE   0x4604UL
#define J804_ANE_PRIMARY_IRQ   788U /* /arm-io/ane interrupts[2] (< 1020 identity) */

struct ane_adt_segment {
    u64 phys;
    u64 virt;
    u64 remap;
    u32 size;
    u32 flags;
} PACKED;

struct ane_adt_dapf_rec {
    u64 start;
    u64 end;
    u32 r20;
    u32 unk1;
    u32 r4;
    u32 unk2[5];
    u8 unk3;
    u8 r0h;
    u8 r0l;
    u8 unk4;
} PACKED;

static bool ane_prepared;
static struct j804_ane_handoff ane_handoff;
static DECLARE_SPINLOCK(ane_tlbi_lock);

static u64 ane_mbox_recv_hi_latch;
static u64 ane_mbox_send_lo_latch;

static u32 ane_crc32(const u8 *data, u32 len)
{
    u32 crc = 0xffffffffu;
    for (u32 i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++)
            crc = (crc >> 1) ^ (0xedb88320u & (u32)-(s32)(crc & 1u));
    }
    return ~crc;
}

bool hv_ane_j804_ready(void)
{
    return ane_prepared;
}

static inline void ane_gen3_tlbi_broadcast(u64 lo, u64 hi)
{
    asm volatile("stp %0, %1, [%2]\n"
                 "dsb ish\n"
                 ".inst 0xd50881bf\n" /* tlbi vale1os, xzr */
                 "dsb osh\n"
                 :
                 : "r"(lo), "r"(hi), "r"(J804_ANE_TLBI_APERTURE)
                 : "memory");
}

bool hv_ane_j804_tlbi_hvc(u64 regs[4])
{
    if (regs[0] != HV_WINDOWS_ANE_TLBI_CALL)
        return false;

    s64 status = -1;
    if (!ane_prepared)
        goto out;

    /* SID 0 ONLY across all four ANE Gen3 DARTs (never touch Exclave SIDs 1..7). */
    static const u64 darts[4] = {
        J804_ANE_DART0_BASE,
        J804_ANE_DART1_BASE,
        J804_ANE_DART2_BASE,
        J804_ANE_DART3_BASE,
    };

    spin_lock(&ane_tlbi_lock);
    dma_wmb();
    for (unsigned int i = 0; i < 4; i++) {
        u64 route = (u64)(read32(darts[i] + J804_DART_GEN3_ROUTE) & 0xFU);
        u64 lo = BIT(60) | (route << 56); /* SID 0 whole-SID invalidation */
        ane_gen3_tlbi_broadcast(lo, 0);
    }
    spin_unlock(&ane_tlbi_lock);
    status = 0;

out:
    regs[0] = HV_WINDOWS_ANE_TLBI_ACK;
    regs[1] = (u64)status;
    regs[2] = 0;
    regs[3] = 0;
    return true;
}

static bool ane_mbox_alias_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    u64 reg = addr - HV_ANE_MBOX_ALIAS_BASE;
    u64 phys_base = J804_POSTOFFICE_PAGE + J804_ANE_MBOX_OFF;

    if (reg >= J804_ANE_MBOX_SIZE) {
        if (!write) {
            val[0] = 0;
            if (width > 3)
                val[1] = 0;
        }
        return true;
    }

    if (width == 4 && !(reg & 15)) {
        if (write) {
            asm volatile("stp %0, %1, [%2]"
                         :
                         : "r"(val[0]), "r"(val[1]), "r"(phys_base + reg)
                         : "memory");
        } else {
            u64 lo = 0, hi = 0;
            asm volatile("ldp %0, %1, [%2]" : "=r"(lo), "=r"(hi) : "r"(phys_base + reg) : "memory");
            val[0] = lo;
            val[1] = hi;
        }
        return true;
    }

    if (width == 3 && !(reg & 7)) {
        if (!write) {
            if (reg == 0x00UL) {
                u64 lo = 0, hi = 0;
                asm volatile("ldp %0, %1, [%2]"
                             : "=r"(lo), "=r"(hi)
                             : "r"(phys_base + 0x00UL)
                             : "memory");
                ane_mbox_recv_hi_latch = hi;
                val[0] = lo;
            } else if (reg == 0x08UL) {
                val[0] = ane_mbox_recv_hi_latch;
            } else {
                val[0] = read64(phys_base + reg);
            }
        } else {
            if (reg == 0x10UL) {
                ane_mbox_send_lo_latch = val[0];
            } else if (reg == 0x18UL) {
                u64 lo = ane_mbox_send_lo_latch;
                u64 hi = val[0];
                asm volatile("stp %0, %1, [%2]"
                             :
                             : "r"(lo), "r"(hi), "r"(phys_base + 0x10UL)
                             : "memory");
            } else {
                write64(phys_base + reg, val[0]);
            }
        }
        return true;
    }

    if (width == 2 && !(reg & 3)) {
        if (write)
            write32(phys_base + reg, (u32)val[0]);
        else
            val[0] = read32(phys_base + reg);
        return true;
    }

    if (!write) {
        val[0] = 0;
        if (width > 3)
            val[1] = 0;
    }
    return true;
}

int hv_ane_j804_prepare(void)
{
    if (chip_id != T8152 || board_id != J804_BOARD_ID || !hv_t8152_policy_armed())
        return 0;
    if (ane_prepared)
        return 0;

    int ane_node = adt_path_offset(adt, "/arm-io/ane");
    int nub_node = adt_path_offset(adt, "/arm-io/ane/iop-ane-nub");
    int dart_node = adt_path_offset(adt, "/arm-io/dart-ane");
    int chosen = adt_path_offset(adt, "/chosen");
    if (ane_node < 0 || nub_node < 0 || dart_node < 0 || chosen < 0)
        return 0;

    u32 preloaded = 0;
    if (ADT_GETPROP(adt, nub_node, "pre-loaded", &preloaded) != sizeof(preloaded) || !preloaded) {
        printf("HV: T8152 ANE: firmware not pre-loaded in ADT; skipping ANE\n");
        return 0;
    }

    u32 seg_len = 0;
    const struct ane_adt_segment *segs = adt_getprop(adt, ane_node, "segment-ranges", &seg_len);
    if (!segs || seg_len < 2 * sizeof(*segs))
        segs = adt_getprop(adt, nub_node, "segment-ranges", &seg_len);
    if (!segs || seg_len < 2 * sizeof(*segs)) {
        printf("HV: T8152 ANE: missing segment-ranges; skipping ANE\n");
        return 0;
    }

    struct ane_adt_segment seg_text, seg_data;
    memcpy(&seg_text, &segs[0], sizeof(seg_text));
    memcpy(&seg_data, &segs[1], sizeof(seg_data));

    u64 dram_base = 0, dram_size = 0;
    if (ADT_GETPROP(adt, chosen, "dram-base", &dram_base) != sizeof(dram_base) ||
        ADT_GETPROP(adt, chosen, "dram-size", &dram_size) != sizeof(dram_size)) {
        printf("HV: T8152 ANE: missing dram-base/dram-size; skipping ANE\n");
        return 0;
    }

    (void)hv_pmp_j804_prepare();

    u64 text_sz = ALIGN_UP((u64)seg_text.size, SZ_16K);
    u64 data_sz = ALIGN_UP((u64)seg_data.size, SZ_16K);
    u32 text_crc = ane_crc32((const u8 *)seg_text.phys, seg_text.size);

    /* Deny ANE __TEXT from Stage-2 (DART-only RO); admit __DATA RW for cold restarts. */
    if (hv_t8152_gpu_deny(seg_text.phys, seg_text.phys + text_sz, "ANE firmware __TEXT") < 0)
        return -1;
    if (hv_t8152_gpu_fw_allow(seg_data.phys, data_sz, false, dram_base, dram_base + dram_size,
                              "ANE firmware __DATA") < 0 ||
        hv_map_hw(seg_data.phys, seg_data.phys, data_sz) < 0) {
        printf("HV: T8152 ANE: failed to admit/map __DATA [0x%lx +0x%lx)\n", seg_data.phys,
               data_sz);
        return -1;
    }

    /* Non-overlapping ANE engine + quad Gen3 DART + DAPF sub-apertures (clear of pmgr-child). */
    static const struct {
        u64 base;
        u64 size;
        const char *name;
    } regions[] = {
        {J804_ANE_ENGINE_BASE, J804_ANE_BRIDGE_SIZE, "Borealis ANE bridge (AURA815A)"},
        {J804_ANE_RVBAR_BASE, J804_ANE_RVBAR_SIZE, "Borealis ANE RVBAR (AURA815A)"},
        {J804_ANE_ASC_BASE, J804_ANE_ASC_SIZE, "Borealis ANE ASC (AURA815A)"},
        {J804_ANE_DART0_BASE, J804_ANE_DART_SIZE, "Borealis dart-ane0 (AURA815A)"},
        {J804_ANE_DAPF_BASE, J804_ANE_DAPF_SIZE, "Borealis dart-ane DAPF (AURA815A)"},
        {J804_ANE_DART1_BASE, J804_ANE_DART_SIZE, "Borealis dart-ane1 (AURA815A)"},
        {J804_ANE_DART2_BASE, J804_ANE_DART_SIZE, "Borealis dart-ane2 (AURA815A)"},
        {J804_ANE_DART3_BASE, J804_ANE_DART_SIZE, "Borealis dart-ane3 (AURA815A)"},
        {J804_ANE_CTRL_BASE, J804_ANE_CTRL_SIZE, "Borealis ANE ctrl/CE (AURA815A)"},
        {J804_ANE_TELEM_BASE, J804_ANE_TELEM_SIZE, "Borealis ANE telem (AURA815A)"},
    };
    for (unsigned int i = 0; i < ARRAY_SIZE(regions); i++) {
        if (hv_t8152_borealis_mmio_allow(regions[i].base, regions[i].size, regions[i].name) < 0)
            return -1;
    }

    if (hv_map_hook(HV_ANE_MBOX_ALIAS_BASE, ane_mbox_alias_hook, HV_ANE_MBOX_ALIAS_SIZE) < 0) {
        printf("HV: T8152 ANE: mbox alias hook failed at 0x%lx\n", HV_ANE_MBOX_ALIAS_BASE);
        return -1;
    }

    memset(&ane_handoff, 0, sizeof(ane_handoff));
    ane_handoff.magic = J804_ANE_HANDOFF_MAGIC;
    ane_handoff.version = J804_ANE_HANDOFF_VERSION;
    ane_handoff.chip_id = 0x8152u;
    ane_handoff.flags = 1u;
    ane_handoff.text_phys = seg_text.phys;
    ane_handoff.text_iova = seg_text.remap;
    ane_handoff.text_size = seg_text.size;
    ane_handoff.text_crc32 = text_crc;
    ane_handoff.data_phys = seg_data.phys;
    ane_handoff.data_iova = seg_data.remap;
    ane_handoff.data_size = seg_data.size;
    u32 ane_type = 0x310u;
    (void)ADT_GETPROP(adt, ane_node, "ane-type", &ane_type);
    ane_handoff.ane_type = ane_type;
    ane_handoff.engine_pa = J804_ANE_ENGINE_BASE;
    ane_handoff.mbox_alias_pa = HV_ANE_MBOX_ALIAS_BASE;
    ane_handoff.psd_pa = J804_ANE_PSD_PA;
    ane_handoff.pmgr0_pa = J804_ANE_PMGR0_PA;
    ane_handoff.pmgr_sub_pa = J804_ANE_PMGR_SUB_PA;
    ane_handoff.tlbi_hvc_call = HV_WINDOWS_ANE_TLBI_CALL;

    u32 dapf_len = 0;
    const struct ane_adt_dapf_rec *dapf = adt_getprop(adt, dart_node, "dapf-instance-0", &dapf_len);
    if (dapf && dapf_len >= sizeof(*dapf)) {
        u32 n = dapf_len / sizeof(*dapf);
        if (n > 5u)
            n = 5u;
        ane_handoff.dapf_count = n;
        for (u32 i = 0; i < n; i++) {
            struct ane_adt_dapf_rec rec;
            memcpy(&rec, &dapf[i], sizeof(rec));
            ane_handoff.dapf[i].start = rec.start;
            ane_handoff.dapf[i].end = rec.end;
        }
    }

    void *handoff_page = memalign(SZ_16K, HV_ANE_HANDOFF_SIZE);
    if (!handoff_page)
        return -1;
    memset(handoff_page, 0, HV_ANE_HANDOFF_SIZE);
    memcpy(handoff_page, &ane_handoff, sizeof(ane_handoff));
    dc_civac_range(handoff_page, HV_ANE_HANDOFF_SIZE);
    sysop("dsb sy");
    if (hv_t8152_allow(HV_ANE_HANDOFF_BASE, (u64)handoff_page, HV_ANE_HANDOFF_SIZE, true,
                       "Borealis ANE handoff page") < 0 ||
        hv_map_hw_ro(HV_ANE_HANDOFF_BASE, (u64)handoff_page, HV_ANE_HANDOFF_SIZE) < 0) {
        printf("HV: T8152 ANE: handoff RO mapping failed at 0x%lx\n", HV_ANE_HANDOFF_BASE);
        return -1;
    }

    if (hv_aic_alias_t8152_ane(J804_ANE_PRIMARY_IRQ, true) < 0) {
        printf("HV: T8152 ANE: failed to publish AIC IRQ %u\n", J804_ANE_PRIMARY_IRQ);
        return -1;
    }

    ane_prepared = true;
    printf("HV: T8152 ANE: ready (handoff 0x%lx, mbox 0x%lx, type=0x%x, dapf=%u, text 0x%lx+0x%x "
           "crc=0x%08x, data 0x%lx+0x%x)\n",
           HV_ANE_HANDOFF_BASE, HV_ANE_MBOX_ALIAS_BASE, ane_handoff.ane_type,
           ane_handoff.dapf_count, ane_handoff.text_phys, ane_handoff.text_size,
           ane_handoff.text_crc32, ane_handoff.data_phys, ane_handoff.data_size);
    return 0;
}
