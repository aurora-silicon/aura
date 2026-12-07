/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * J804 (T8152, board_id 0x22) FaceTime HD Camera (AppleIsp / ACPI\AURA8190)
 * EL2 Stage-2 pass-through, shared page hooks, RO handoff page, and Gen3
 * DART TLBI HVC (whole-SID and exact-range).
 */

#include "hv_isp_j804.h"
#include "adt.h"
#include "dapf.h"
#include "exception.h"
#include "hv.h"
#include "hv_gpu.h"
#include "hv_pmp_j804.h"
#include "hv_t8152.h"
#include "malloc.h"
#include "memory.h"
#include "smp.h"
#include "soc.h"
#include "string.h"
#include "utils.h"

#define J804_BOARD_ID 0x22

#define J804_ISP_BASE        0x32C000000UL
#define J804_ISP_BASE_SIZE   0x8000UL
#define J804_ISP_VBAR_BASE   0x32D050000UL
#define J804_ISP_VBAR_SIZE   0x4000UL
#define J804_ISP_ASC_BASE    0x32D600000UL
#define J804_ISP_ASC_SIZE    0x74000UL
#define J804_ISP_DART0_BASE  0x32E940000UL
#define J804_ISP_DART1_BASE  0x32E960000UL
#define J804_ISP_DART2_BASE  0x32E980000UL
#define J804_ISP_DART_SIZE   0xC000UL
#define J804_ISP_DAPF_BASE   0x32E950000UL
#define J804_ISP_DAPF_SIZE   0x4000UL
#define J804_ISP_WDT_BASE    0x36FB10000UL
#define J804_ISP_WDT_SIZE    0x8000UL
#define J804_ISP_RT_PIO_BASE 0x36E92C000UL
#define J804_ISP_BK_PIO_BASE 0x36E928000UL /* 16 KiB aligned page covering BULK PIODMA 0x36E92A000 */
#define J804_ISP_FETCH_BASE  0x36D804000UL
#define J804_ISP_PIO_SIZE    0x4000UL

#define J804_POSTOFFICE_PAGE  0x316020000UL
#define J804_ISP_MBOX_OFF     0xE00UL
#define J804_ISP_MBOX_SIZE    0x80UL
#define J804_PMGR2_PSD_PAGE   0x303A10000UL
#define J804_PMGR2_PSD_OFF    0x2200UL
#define J804_PMGR2_PSD_SIZE   0x400UL /* services 34..37 */
#define J804_ISP_HS_PAGE      0x32E9A0000UL
#define J804_ISP_HS_OFF       0x1000UL
#define J804_ISP_HS_SIZE      0x20UL
#define J804_SEC_GPIO_PAGE    0x35A000000UL
#define J804_ISP_CIL_GPIO_OFF 0x340UL /* secure GPIO pin 208 */

#define J804_ISP_TLBI_APERTURE 0x200000580UL
#define J804_DART_GEN3_ROUTE   0x4604UL

struct isp_adt_segment {
    u64 phys;
    u64 virt;
    u64 remap;
    u32 size;
    u32 flags;
} PACKED;

static bool isp_prepared;
static struct j804_isp_handoff isp_handoff;
static DECLARE_SPINLOCK(isp_tlbi_lock);

bool hv_isp_j804_ready(void)
{
    return isp_prepared;
}

static inline void isp_gen3_tlbi_broadcast(u64 lo, u64 hi)
{
    asm volatile("stp %0, %1, [%2]\n"
                 "dsb ish\n"
                 ".inst 0xd50881bf\n" /* tlbi vale1os, xzr */
                 "dsb osh\n"
                 :
                 : "r"(lo), "r"(hi), "r"(J804_ISP_TLBI_APERTURE)
                 : "memory");
}

bool hv_isp_j804_tlbi_hvc(u64 regs[4])
{
    if (regs[0] != HV_WINDOWS_ISP_TLBI_CALL)
        return false;

    s64 status = -1;
    if (!isp_prepared)
        goto out;

    u64 mode = regs[1];
    u64 first_iova = regs[2];
    u64 last_iova = regs[3];
    if (mode > 1ULL) {
        status = -2;
        goto out;
    }

    static const u64 darts[3] = {J804_ISP_DART0_BASE, J804_ISP_DART1_BASE, J804_ISP_DART2_BASE};
    u64 first_page = (first_iova & 0xFFFFFFFFFULL) >> 14;
    u64 last_page = (last_iova & 0xFFFFFFFFFULL) >> 14;

    spin_lock(&isp_tlbi_lock);
    dma_wmb();
    for (unsigned int i = 0; i < 3; i++) {
        u64 route = (u64)(read32(darts[i] + J804_DART_GEN3_ROUTE) & 0xFU);
        u64 lo, hi;
        if (mode == 0) {
            /* Whole-SID 0 invalidation. */
            lo = BIT(60) | (route << 56);
            hi = 0;
        } else {
            /* Exact-range page invalidation. */
            lo = BIT(61) | BIT(60) | (route << 56) | (first_page << 14);
            hi = last_page << 14;
        }
        isp_gen3_tlbi_broadcast(lo, hi);
    }
    spin_unlock(&isp_tlbi_lock);
    status = 0;

out:
    regs[0] = HV_WINDOWS_ISP_TLBI_ACK;
    regs[1] = (u64)status;
    regs[2] = 0;
    regs[3] = 0;
    return true;
}

static u64 isp_mbox_recv_hi_latch;
static u64 isp_mbox_send_lo_latch;

static bool isp_mbox_window_rw(u64 reg, u64 *val, bool write, int width)
{
    u64 phys_base = J804_POSTOFFICE_PAGE + J804_ISP_MBOX_OFF;
    if (reg >= J804_ISP_MBOX_SIZE)
        return false;

    /* T8152 post-office mailboxes require 128-bit LDP/STP on +0x00 (RECV) and +0x10 (SEND).
     * Support both native 128-bit (width==4) and split 64-bit guest accesses (width==3). */
    if (width == 4 && !(reg & 15)) {
        if (write) {
            asm volatile("stp %0, %1, [%2]"
                         :
                         : "r"(val[0]), "r"(val[1]), "r"(phys_base + reg)
                         : "memory");
        } else {
            u64 lo = 0, hi = 0;
            asm volatile("ldp %0, %1, [%2]"
                         : "=r"(lo), "=r"(hi)
                         : "r"(phys_base + reg)
                         : "memory");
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
                isp_mbox_recv_hi_latch = hi;
                val[0] = lo;
            } else if (reg == 0x08UL) {
                val[0] = isp_mbox_recv_hi_latch;
            } else {
                val[0] = read64(phys_base + reg);
            }
        } else {
            if (reg == 0x10UL) {
                isp_mbox_send_lo_latch = val[0];
            } else if (reg == 0x18UL) {
                u64 lo = isp_mbox_send_lo_latch;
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

bool hv_isp_j804_mbox_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    if (!isp_prepared)
        return false;
    u64 off = addr - J804_POSTOFFICE_PAGE;
    if (off < J804_ISP_MBOX_OFF || off >= J804_ISP_MBOX_OFF + J804_ISP_MBOX_SIZE)
        return false;
    return isp_mbox_window_rw(off - J804_ISP_MBOX_OFF, val, write, width);
}

static bool isp_mbox_alias_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    u64 reg = addr - HV_ISP_MBOX_ALIAS_BASE;
    if (reg < J804_ISP_MBOX_SIZE)
        return isp_mbox_window_rw(reg, val, write, width);
    if (!write) {
        val[0] = 0;
        if (width > 3)
            val[1] = 0;
    }
    return true;
}

static bool isp_mbox_standalone_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write,
                                     int width)
{
    if (hv_isp_j804_mbox_hook(ctx, addr, val, write, width))
        return true;
    if (!write) {
        val[0] = 0;
        if (width > 3)
            val[1] = 0;
    }
    return true;
}

static bool isp_psd_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    u64 off = addr - J804_PMGR2_PSD_PAGE;
    if (width == 2 && !(off & 3) && off >= J804_PMGR2_PSD_OFF &&
        off < J804_PMGR2_PSD_OFF + J804_PMGR2_PSD_SIZE) {
        u64 reg = off & 0xFFUL;
        if (reg == 0x80 || reg == 0x90 || reg == 0xBC) {
            if (write)
                write32(addr, (u32)val[0]);
            else
                val[0] = read32(addr);
            return true;
        }
    }
    if (!write) {
        val[0] = 0;
        if (width > 3)
            val[1] = 0;
    }
    return true;
}

static bool isp_handshake_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    u64 off = addr - J804_ISP_HS_PAGE;
    if (width == 2 && !(off & 3) && off >= J804_ISP_HS_OFF &&
        off < J804_ISP_HS_OFF + J804_ISP_HS_SIZE) {
        if (write)
            write32(addr, (u32)val[0]);
        else
            val[0] = read32(addr);
        return true;
    }
    if (!write) {
        val[0] = 0;
        if (width > 3)
            val[1] = 0;
    }
    return true;
}

static bool isp_cil_gpio_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    u64 off = addr - J804_SEC_GPIO_PAGE;
    if (off == J804_ISP_CIL_GPIO_OFF && width == 2) {
        if (write)
            write32(addr, (u32)val[0]);
        else
            val[0] = read32(addr);
        return true;
    }
    if (!write) {
        val[0] = 0;
        if (width > 3)
            val[1] = 0;
    }
    return true;
}

struct isp_adt_dapf_entry {
    u64 start;
    u64 end;
    u32 r20;
    u32 unk1;
    u32 r4;
    u32 unk2[5];
    u8 unk3;
    u8 r0_hi;
    u8 r0_lo;
    u8 unk4;
} PACKED;

static int isp_parse_dapf_windows(struct j804_isp_dapf_win *out, int max)
{
    int node = adt_path_offset(adt, "/arm-io/dart-isp");
    if (node < 0)
        return -1;
    u32 len = 0;
    const u8 *raw = adt_getprop(adt, node, "dapf-instance-0", &len);
    if (!raw || !len)
        return -1;

    u32 stride = 0;
    if ((len % 52U) == 0)
        stride = 52U;
    else if ((len % 56U) == 0)
        stride = 56U;
    else {
        printf("HV: T8152 ISP: unexpected dapf-instance-0 len %u\n", len);
        return -1;
    }

    int count = (int)(len / stride);
    if (count <= 0 || count > max)
        return -1;

    for (int i = 0; i < count; i++) {
        struct isp_adt_dapf_entry e;
        memcpy(&e, raw + (u32)i * stride, sizeof(e));
        out[i].start = e.start;
        out[i].end = e.end;
        out[i].r20 = e.r20;
        out[i].pad = 0;
    }
    return count;
}

int hv_isp_j804_prepare(void)
{
    if (chip_id != T8152 || board_id != J804_BOARD_ID || !hv_t8152_policy_armed())
        return 0;
    if (isp_prepared)
        return 0;

    int isp_node = adt_path_offset(adt, "/arm-io/isp");
    int chosen = adt_path_offset(adt, "/chosen");
    if (isp_node < 0 || chosen < 0) {
        printf("HV: T8152 ISP: missing /arm-io/isp or /chosen; skipping ISP\n");
        return 0;
    }

    u32 sr_len = 0;
    const struct isp_adt_segment *segs = adt_getprop(adt, isp_node, "segment-ranges", &sr_len);
    if (!segs || sr_len < 2 * sizeof(*segs)) {
        printf("HV: T8152 ISP: missing segment-ranges (%u bytes); skipping ISP\n", sr_len);
        return 0;
    }

    struct isp_adt_segment seg_text, seg_data;
    memcpy(&seg_text, &segs[0], sizeof(seg_text));
    memcpy(&seg_data, &segs[1], sizeof(seg_data));

    u64 dram_base = 0, dram_size = 0;
    if (ADT_GETPROP(adt, chosen, "dram-base", &dram_base) != sizeof(dram_base) ||
        ADT_GETPROP(adt, chosen, "dram-size", &dram_size) != sizeof(dram_size)) {
        printf("HV: T8152 ISP: missing /chosen dram-base/dram-size; skipping ISP\n");
        return 0;
    }

    struct j804_isp_dapf_win parsed_dapf[12];
    int dapf_n = isp_parse_dapf_windows(parsed_dapf, 12);
    if (dapf_n <= 0 || dapf_n > 12) {
        printf("HV: T8152 ISP: dapf-instance-0 parse failed (%d); skipping ISP\n", dapf_n);
        return 0;
    }

    /* Start PMP in EL2 first so ISP PMP_CTRL_SET succeeds. */
    (void)hv_pmp_j804_prepare();

    /* Deny ISP __TEXT from Stage-2, admit ISP __DATA RW for snapshot/restore & crashlog. */
    u64 text_sz = ALIGN_UP((u64)seg_text.size, SZ_16K);
    u64 data_sz = ALIGN_UP((u64)seg_data.size, SZ_16K);
    if (hv_t8152_gpu_deny(seg_text.phys, seg_text.phys + text_sz, "ISP firmware __TEXT") < 0)
        return -1;
    if (hv_t8152_gpu_fw_allow(seg_data.phys, data_sz, false, dram_base, dram_base + dram_size,
                              "ISP firmware __DATA") < 0 ||
        hv_map_hw(seg_data.phys, seg_data.phys, data_sz) < 0) {
        printf("HV: T8152 ISP: failed to admit/map __DATA [0x%lx +0x%lx)\n", seg_data.phys,
               data_sz);
        return -1;
    }

    static const struct {
        u64 base;
        u64 size;
        const char *name;
    } regions[] = {
        {J804_ISP_BASE, J804_ISP_BASE_SIZE, "Borealis ISP base (AURA8190)"},
        {J804_ISP_VBAR_BASE, J804_ISP_VBAR_SIZE, "Borealis ISP vbar (AURA8190)"},
        {J804_ISP_ASC_BASE, J804_ISP_ASC_SIZE, "Borealis ISP ASC (AURA8190)"},
        {J804_ISP_DART0_BASE, J804_ISP_DART_SIZE, "Borealis dart-isp0 (AURA8190)"},
        {J804_ISP_DART1_BASE, J804_ISP_DART_SIZE, "Borealis dart-isp1 (AURA8190)"},
        {J804_ISP_DART2_BASE, J804_ISP_DART_SIZE, "Borealis dart-isp2 (AURA8190)"},
        {J804_ISP_DAPF_BASE, J804_ISP_DAPF_SIZE, "Borealis dart-isp DAPF (AURA8190)"},
        {J804_ISP_WDT_BASE, J804_ISP_WDT_SIZE, "Borealis ISP capture WDT (AURA8190)"},
        {J804_ISP_RT_PIO_BASE, J804_ISP_PIO_SIZE, "Borealis ISP RT PIODMA (AURA8190)"},
        {J804_ISP_BK_PIO_BASE, J804_ISP_PIO_SIZE, "Borealis ISP BULK PIODMA (AURA8190)"},
        {J804_ISP_FETCH_BASE, J804_ISP_PIO_SIZE, "Borealis ISP DescFetch (AURA8190)"},
    };

    for (unsigned int i = 0; i < ARRAY_SIZE(regions); i++) {
        if (hv_t8152_borealis_mmio_allow(regions[i].base, regions[i].size, regions[i].name) < 0)
            return -1;
    }

    if (hv_map_hook(J804_PMGR2_PSD_PAGE, isp_psd_hook, SZ_16K) < 0 ||
        hv_map_hook(J804_ISP_HS_PAGE, isp_handshake_hook, SZ_16K) < 0 ||
        hv_map_hook(J804_SEC_GPIO_PAGE, isp_cil_gpio_hook, SZ_16K) < 0) {
        printf("HV: T8152 ISP: failed to install shared hooks\n");
        return -1;
    }

    if (!hv_gpu_mbox_hooked()) {
        if (hv_map_hook(J804_POSTOFFICE_PAGE, isp_mbox_standalone_hook, SZ_16K) < 0) {
            printf("HV: T8152 ISP: post-office mailbox hook failed\n");
            return -1;
        }
    }

    memset(&isp_handoff, 0, sizeof(isp_handoff));
    isp_handoff.magic = J804_ISP_HANDOFF_MAGIC;
    isp_handoff.version = J804_ISP_HANDOFF_VERSION;
    isp_handoff.flags =
        J804_ISP_FLAG_DATA_MAPPED | (hv_pmp_j804_running() ? J804_ISP_FLAG_PMP_RUNNING : 0U);
    isp_handoff.platform_id = 0x78U;
    ADT_GETPROP(adt, isp_node, "sensor-type", &isp_handoff.platform_id);
    isp_handoff.text_phys = seg_text.phys;
    isp_handoff.text_iova = seg_text.remap;
    isp_handoff.text_size = seg_text.size;
    isp_handoff.data_phys = seg_data.phys;
    isp_handoff.data_iova = seg_data.remap;
    isp_handoff.data_size = seg_data.size;
    ADT_GETPROP(adt, isp_node, "lpdprx_cfg_fuse76", &isp_handoff.lpdprx_fuses[0]);
    ADT_GETPROP(adt, isp_node, "lpdprx_cfg_fuse532", &isp_handoff.lpdprx_fuses[1]);
    ADT_GETPROP(adt, isp_node, "lpdprx_cfg_fuse549", &isp_handoff.lpdprx_fuses[2]);
    isp_handoff.dapf_count = (u32)dapf_n;
    for (int i = 0; i < dapf_n; i++) {
        isp_handoff.dapf[i] = parsed_dapf[i];
    }

    /* Back the RO handoff page with real RAM so Windows RtlCopyMemory (NEON ld1) works cleanly. */
    void *handoff_page = memalign(SZ_16K, HV_ISP_HANDOFF_SIZE);
    if (!handoff_page) {
        printf("HV: T8152 ISP: cannot allocate handoff page\n");
        return -1;
    }
    memset(handoff_page, 0, HV_ISP_HANDOFF_SIZE);
    memcpy(handoff_page, &isp_handoff, sizeof(isp_handoff));
    dc_civac_range(handoff_page, HV_ISP_HANDOFF_SIZE);
    sysop("dsb sy");
    if (hv_t8152_allow(HV_ISP_HANDOFF_BASE, (u64)handoff_page, HV_ISP_HANDOFF_SIZE, true,
                       "Borealis ISP handoff page") < 0 ||
        hv_map_hw_ro(HV_ISP_HANDOFF_BASE, (u64)handoff_page, HV_ISP_HANDOFF_SIZE) < 0) {
        printf("HV: T8152 ISP: handoff RO mapping failed at 0x%lx\n", HV_ISP_HANDOFF_BASE);
        return -1;
    }
    if (hv_map_hook(HV_ISP_MBOX_ALIAS_BASE, isp_mbox_alias_hook, HV_ISP_MBOX_ALIAS_SIZE) < 0) {
        printf("HV: T8152 ISP: mailbox alias hook failed at 0x%lx\n", HV_ISP_MBOX_ALIAS_BASE);
        return -1;
    }

    isp_prepared = true;
    printf("HV: T8152 ISP: ready (handoff 0x%lx, platform 0x%x, text 0x%lx+0x%lx, "
           "data 0x%lx+0x%lx, %u dapf, pmp=%d)\n",
           HV_ISP_HANDOFF_BASE, isp_handoff.platform_id, isp_handoff.text_phys,
           isp_handoff.text_size, isp_handoff.data_phys, isp_handoff.data_size,
           isp_handoff.dapf_count, hv_pmp_j804_running() ? 1 : 0);
    return 0;
}
