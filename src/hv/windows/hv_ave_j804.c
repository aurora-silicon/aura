/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * J804 (T8152, board_id 0x22) Apple Video Encoder (AVE / AppleAve.sys)
 * EL2 Stage-2 pass-through, RO handoff page, and Gen3 DART TLBI HVC.
 *
 * Keeps /arm-io/dart-ave's iBoot-inherited CPU_DAPF filter untouched, denies
 * AVE __TEXT from Stage-2 (hashing it in EL2), admits AVE __DATA RW for
 * pristine snapshot/restore, and exposes PMGR2 PSD service #51 (0x303A13300)
 * through the shared borealis_psd_hook in hv_borealis_j804.c.
 */

#include "hv_ave_j804.h"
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

#define J804_AVE_DART_BASE   0x283020000UL
#define J804_AVE_DART_SIZE   0xC000UL
#define J804_AVE_MBOX_BASE   0x283050000UL
#define J804_AVE_MBOX_SIZE   0x4000UL
#define J804_AVE_CODEC_BASE  0x283064000UL
#define J804_AVE_CODEC_SIZE  0x4000UL
#define J804_AVE_COPROC_BASE 0x281000000UL
#define J804_AVE_COPROC_SIZE 0x7F4000UL
#define J804_AVE_PSD_PA      0x303A13300UL

#define J804_AVE_TLBI_APERTURE 0x200000380UL
#define J804_DART_GEN3_ROUTE   0x4604UL

struct ave_adt_segment {
    u64 phys;
    u64 virt;
    u64 remap;
    u32 size;
    u32 flags;
} PACKED;

static bool ave_prepared;
static struct j804_ave_handoff ave_handoff;
static DECLARE_SPINLOCK(ave_tlbi_lock);

static u32 ave_crc32(const u8 *data, u32 len)
{
    u32 crc = 0xffffffffu;
    for (u32 i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++)
            crc = (crc >> 1) ^ (0xedb88320u & (u32)-(s32)(crc & 1u));
    }
    return ~crc;
}

bool hv_ave_j804_ready(void)
{
    return ave_prepared;
}

static inline void ave_gen3_tlbi_broadcast(u64 lo, u64 hi)
{
    asm volatile("stp %0, %1, [%2]\n"
                 "dsb ish\n"
                 ".inst 0xd50881bf\n" /* tlbi vale1os, xzr */
                 "dsb osh\n"
                 :
                 : "r"(lo), "r"(hi), "r"(J804_AVE_TLBI_APERTURE)
                 : "memory");
}

bool hv_ave_j804_tlbi_hvc(u64 regs[4])
{
    if (regs[0] != HV_WINDOWS_AVE_TLBI_CALL)
        return false;

    s64 status = -1;
    if (!ave_prepared)
        goto out;

    /* regs[1] = sid (0..15) or 0xFFFF to invalidate all 16 SIDs */
    u64 sid = regs[1];
    if (sid >= 16ULL && sid != 0xFFFFULL) {
        status = -2;
        goto out;
    }

    spin_lock(&ave_tlbi_lock);
    dma_wmb();
    u64 route = (u64)(read32(J804_AVE_DART_BASE + J804_DART_GEN3_ROUTE) & 0xFU);
    if (sid == 0xFFFFULL) {
        for (u64 s = 0; s < 16ULL; s++) {
            u64 lo = BIT(60) | (route << 56) | (s << 48);
            ave_gen3_tlbi_broadcast(lo, 0);
        }
    } else {
        u64 lo = BIT(60) | (route << 56) | (sid << 48);
        ave_gen3_tlbi_broadcast(lo, 0);
    }
    spin_unlock(&ave_tlbi_lock);
    status = 0;

out:
    regs[0] = HV_WINDOWS_AVE_TLBI_ACK;
    regs[1] = (u64)status;
    regs[2] = 0;
    regs[3] = 0;
    return true;
}

int hv_ave_j804_prepare(void)
{
    if (chip_id != T8152 || board_id != J804_BOARD_ID || !hv_t8152_policy_armed())
        return 0;
    if (ave_prepared)
        return 0;

    int ave_node = adt_path_offset(adt, "/arm-io/ave");
    int dart_node = adt_path_offset(adt, "/arm-io/dart-ave");
    int chosen = adt_path_offset(adt, "/chosen");
    if (ave_node < 0 || dart_node < 0 || chosen < 0)
        return 0;

    u32 preloaded = 0;
    if (ADT_GETPROP(adt, ave_node, "pre-loaded", &preloaded) != sizeof(preloaded) || !preloaded) {
        printf("HV: T8152 AVE: firmware not pre-loaded in ADT; skipping AVE\n");
        return 0;
    }

    u32 seg_len = 0;
    const struct ave_adt_segment *segs = adt_getprop(adt, ave_node, "segment-ranges", &seg_len);
    if (!segs || seg_len < 2 * sizeof(*segs)) {
        printf("HV: T8152 AVE: missing segment-ranges; skipping AVE\n");
        return 0;
    }

    struct ave_adt_segment seg_text, seg_data;
    memcpy(&seg_text, &segs[0], sizeof(seg_text));
    memcpy(&seg_data, &segs[1], sizeof(seg_data));

    u64 dram_base = 0, dram_size = 0;
    if (ADT_GETPROP(adt, chosen, "dram-base", &dram_base) != sizeof(dram_base) ||
        ADT_GETPROP(adt, chosen, "dram-size", &dram_size) != sizeof(dram_size)) {
        printf("HV: T8152 AVE: missing dram-base/dram-size; skipping AVE\n");
        return 0;
    }

    /* Ensure PMP is active so AVE PSD clock/power scaling succeeds. */
    (void)hv_pmp_j804_prepare();

    u64 text_sz = ALIGN_UP((u64)seg_text.size, SZ_16K);
    u64 data_sz = ALIGN_UP((u64)seg_data.size, SZ_16K);
    u32 text_crc = ave_crc32((const u8 *)seg_text.phys, seg_text.size);

    /* Deny AVE __TEXT from Stage-2 (DART-only); admit AVE __DATA RW for snapshot/restore. */
    if (hv_t8152_gpu_deny(seg_text.phys, seg_text.phys + text_sz, "AVE firmware __TEXT") < 0)
        return -1;
    if (hv_t8152_gpu_fw_allow(seg_data.phys, data_sz, false, dram_base, dram_base + dram_size,
                              "AVE firmware __DATA") < 0 ||
        hv_map_hw(seg_data.phys, seg_data.phys, data_sz) < 0) {
        printf("HV: T8152 AVE: failed to admit/map __DATA [0x%lx +0x%lx)\n", seg_data.phys,
               data_sz);
        return -1;
    }

    static const struct {
        u64 base;
        u64 size;
        const char *name;
    } regions[] = {
        {J804_AVE_DART_BASE, J804_AVE_DART_SIZE, "Borealis dart-ave (AVE)"},
        {J804_AVE_MBOX_BASE, J804_AVE_MBOX_SIZE, "Borealis AVE mailbox"},
        {J804_AVE_CODEC_BASE, J804_AVE_CODEC_SIZE, "Borealis AVE codec"},
        {J804_AVE_COPROC_BASE, J804_AVE_COPROC_SIZE, "Borealis AVE coproc"},
    };
    for (unsigned int i = 0; i < ARRAY_SIZE(regions); i++) {
        if (hv_t8152_borealis_mmio_allow(regions[i].base, regions[i].size, regions[i].name) < 0)
            return -1;
    }

    memset(&ave_handoff, 0, sizeof(ave_handoff));
    ave_handoff.magic = J804_AVE_HANDOFF_MAGIC;
    ave_handoff.version = J804_AVE_HANDOFF_VERSION;
    ave_handoff.chip_id = 0x8152u;
    ave_handoff.flags = 1u; /* bit 0: DATA mapped, TEXT CRC valid */
    ave_handoff.text_phys = seg_text.phys;
    ave_handoff.text_iova = seg_text.remap;
    ave_handoff.text_size = seg_text.size;
    ave_handoff.text_crc32 = text_crc;
    ave_handoff.data_phys = seg_data.phys;
    ave_handoff.data_iova = seg_data.remap;
    ave_handoff.data_size = seg_data.size;
    ave_handoff.psd_pa = J804_AVE_PSD_PA;
    ave_handoff.dart_pa = J804_AVE_DART_BASE;
    ave_handoff.mbox_pa = J804_AVE_MBOX_BASE;
    ave_handoff.coproc_pa = J804_AVE_COPROC_BASE;
    ave_handoff.coproc_size = (u32)J804_AVE_COPROC_SIZE;
    ave_handoff.codec_pa = J804_AVE_CODEC_BASE;
    ave_handoff.tlbi_hvc_call = HV_WINDOWS_AVE_TLBI_CALL;

    void *handoff_page = memalign(SZ_16K, HV_AVE_HANDOFF_SIZE);
    if (!handoff_page)
        return -1;
    memset(handoff_page, 0, HV_AVE_HANDOFF_SIZE);
    memcpy(handoff_page, &ave_handoff, sizeof(ave_handoff));
    dc_civac_range(handoff_page, HV_AVE_HANDOFF_SIZE);
    sysop("dsb sy");
    if (hv_t8152_allow(HV_AVE_HANDOFF_BASE, (u64)handoff_page, HV_AVE_HANDOFF_SIZE, true,
                       "Borealis AVE handoff page") < 0 ||
        hv_map_hw_ro(HV_AVE_HANDOFF_BASE, (u64)handoff_page, HV_AVE_HANDOFF_SIZE) < 0) {
        printf("HV: T8152 AVE: handoff RO mapping failed at 0x%lx\n", HV_AVE_HANDOFF_BASE);
        return -1;
    }

    ave_prepared = true;
    printf("HV: T8152 AVE: ready (handoff 0x%lx, text 0x%lx+0x%x crc=0x%08x, data 0x%lx+0x%x)\n",
           HV_AVE_HANDOFF_BASE, ave_handoff.text_phys, ave_handoff.text_size,
           ave_handoff.text_crc32, ave_handoff.data_phys, ave_handoff.data_size);
    return 0;
}
