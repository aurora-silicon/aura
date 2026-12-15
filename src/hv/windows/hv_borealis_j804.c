/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * J804 (T8152, board_id 0x22) Borealis driver Stage-2 pass-through:
 *   - AppleSmcGpio (NTAS0052): SMC ASC, SRAM, and post-office mailbox page
 *   - AppleKbdBacklight (NTAS0051): fpwm0 + shared PMGR PS_FPWM0 register hook
 *
 * The shared PMGR page (0x300700000, 16 KiB) is NEVER mapped as hardware;
 * an SPTE_HOOK forwards only aligned 32-bit reads/writes at exact offset 0xC40
 * (PS_FPWM0) to physical 0x300700C40 and treats every other offset/width as
 * RAZ/WI so no other PMGR registers are exposed to the guest.
 */

#include "hv_borealis_j804.h"
#include "adt.h"
#include "dart.h"
#include "hv.h"
#include "hv_audio_j804.h"
#include "hv_audio_j813.h"
#include "hv_ane_j804.h"
#include "hv_avd_j804.h"
#include "hv_ave_j804.h"
#include "hv_isp_j804.h"
#include "hv_sdxc_j804.h"
#include "hv_sep_j804.h"
#include "hv_t8152.h"
#include "j804_n1.h"
#include "smp.h"
#include "soc.h"
#include "string.h"
#include "utils.h"

#define J804_BOARD_ID 0x22

#define J804_SMC_ASC_BASE  0x30C600000UL
#define J804_SMC_ASC_SIZE  0x74000UL
#define J804_SMC_SRAM_BASE 0x30DE00000UL
#define J804_SMC_SRAM_SIZE 0x120000UL
#define J804_SMC_MBOX_BASE 0x30C710000UL
#define J804_SMC_MBOX_SIZE 0x4000UL

#define J804_FPWM0_BASE 0x331040000UL
#define J804_FPWM0_SIZE 0x4000UL

#define J804_PMGR_PAGE         0x300700000UL
#define J804_PMGR_PAGE_SIZE    0x4000UL
#define J804_PMGR_PS_FPWM0_OFF 0xC40UL

#define J804_PMGR_VENC_SUB_PAGE 0x300708000UL
#define J804_PMGR_VENC_SUB_SIZE 0x4000UL

#define J804_PMGR_ANE_SUB_PAGE 0x30070C000UL
#define J804_PMGR_ANE_SUB_SIZE 0x4000UL

#define J804_PMGR2_PSD_PAGE  0x303A10000UL
#define J804_PMGR2_PSD_PAGE1 0x303A14000UL
#define J804_PMGR2_PSD_SIZE  0x4000UL

#define J804_POSTOFFICE_PAGE 0x316020000UL
#define J804_POSTOFFICE_SIZE 0x4000UL

#define J804_NUB_USBC_PMGR_PAGE 0x308290000UL
#define J804_NUB_USBC_PMGR_SIZE 0x4000UL

#define J804_CIO_RESET_PAGE      0x300780000UL
#define J804_CIO_RESET_SIZE      0x4000UL
#define J804_CIO_RESET_CTRL_OFF  0x30UL
#define J804_CIO_RESET_PORT_MASK ((1U << 2) | (1U << 6)) /* Port 1 and Port 3 only; never Port 0 */

#define J804_SGX_BASE           0x580000000UL
#define J804_SGX_SIZE           0x1000000UL
#define J804_SGX_BOOT_CTRL_PAGE 0x580E90000UL
#define J804_SGX_BOOT_CTRL_SIZE 0x4000UL

static bool borealis_prepared;
static bool unified_ans_pmgr_armed;
static bool unified_usb_pmgr_armed;
static bool unified_gpu_armed;
static bool unified_postoffice_hooked;
static spinlock_t disp_tlbi_lock = SPINLOCK_INIT;

static bool borealis_nub_usbc_pmgr_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write,
                                        int width)
{
    UNUSED(ctx);
    u64 off = addr - J804_NUB_USBC_PMGR_PAGE;
    /* ATC0..3_USB_AON / ATC0..3_USB power states (+0x100..+0x1FC, stride 0x20).
     * Port 0 (+0x100/+0x120) carries the Aura USB proxy and Port 2 (+0x180/+0x1A0)
     * is absent on J804: allow reads across the block but permit writes ONLY on
     * Port 1 (+0x140/+0x160) and Port 3 (+0x1C0/+0x1E0). */
    if (unified_usb_pmgr_armed && width == 2 && off >= 0x100UL && off < 0x200UL && !(off & 0x1fUL)) {
        bool writable =
            (off == 0x140UL || off == 0x160UL || off == 0x1C0UL || off == 0x1E0UL);
        if (write) {
            if (writable)
                write32(addr, (u32)val[0]);
        } else {
            val[0] = read32(addr);
        }
        return true;
    }
    if (!write) {
        val[0] = 0;
        if (width > 3)
            val[1] = 0;
    }
    return true;
}

static bool borealis_cio_reset_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    u64 off = addr - J804_CIO_RESET_PAGE;
    /* Shared pmgr-child cluster_ctl page (0x300780000): forward ONLY aligned 32-bit
     * accesses at CIO_RESET (+0x30), masking writes to Ports 1 and 3 so the guest
     * can never reset Port 0 (Aura USB proxy). */
    if (unified_usb_pmgr_armed && width == 2 && off == J804_CIO_RESET_CTRL_OFF) {
        if (write) {
            u32 req = (u32)val[0] & J804_CIO_RESET_PORT_MASK;
            if (req)
                write32(addr, req);
        } else {
            val[0] = read32(addr);
        }
        return true;
    }
    if (!write) {
        val[0] = 0;
        if (width > 3)
            val[1] = 0;
    }
    return true;
}

static bool borealis_sgx_boot_ctrl_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write,
                                        int width)
{
    UNUSED(ctx);
    u64 off = addr - J804_SGX_BOOT_CTRL_PAGE;
    /* SGX boot-control register (+0x00 inside pmgr-child SGX hole): aligned 32-bit only.
     * Permit reading the word and setting bit 0 from 0x30000/0x30001 during G18G bring-up;
     * every other offset/width in the pmgr-child page stays RAZ/WI. */
    if (unified_gpu_armed && width == 2 && off == 0UL) {
        if (write) {
            u32 cur = read32(addr);
            if ((cur == 0x30000U || cur == 0x30001U) && ((u32)val[0] == (cur | 1U)))
                write32(addr, (u32)val[0]);
        } else {
            val[0] = read32(addr);
        }
        return true;
    }
    if (!write) {
        val[0] = 0;
        if (width > 3)
            val[1] = 0;
    }
    return true;
}

static bool borealis_pmgr_venc_sub_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write,
                                        int width)
{
    UNUSED(ctx);
    u64 off = addr - J804_PMGR_VENC_SUB_PAGE;
    /* VENC_FE (+0x00), VENC_ME (+0x20), VENC_MD_INTRA (+0x40), VENC_MD_INTER (+0x60) */
    if (hv_ave_j804_ready() && width == 2 &&
        (off == 0x00UL || off == 0x20UL || off == 0x40UL || off == 0x60UL)) {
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

static bool borealis_pmgr_ane_sub_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write,
                                       int width)
{
    UNUSED(ctx);
    u64 off = addr - J804_PMGR_ANE_SUB_PAGE;
    /* ANE0_CPU (+0x00), ANE0_TDBASE (+0x20), ANE0_MPM (+0x40) */
    if (hv_ane_j804_ready() && width == 2 && (off == 0x00UL || off == 0x20UL || off == 0x40UL)) {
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

static bool borealis_pmgr2_psd_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write,
                                    int width)
{
    UNUSED(ctx);
    u64 off = addr - J804_PMGR2_PSD_PAGE;
    if (width == 2 && !(off & 3)) {
        u64 reg = off & 0xFFUL;
        if (reg == 0x80 || reg == 0x90 || reg == 0xBC) {
            bool allowed = false;
            /* GPU SGX service 3 (0x0300..0x03FF) */
            if (unified_gpu_armed && off >= 0x0300UL && off < 0x0400UL)
                allowed = true;
            /* ANE services 30..31 (0x1E00..0x1FFF) */
            if (hv_ane_j804_ready() && off >= 0x1E00UL && off < 0x2000UL)
                allowed = true;
            /* ISP services 34..37 (0x2200..0x25FF) */
            if (hv_isp_j804_ready() && off >= 0x2200UL && off < 0x2600UL)
                allowed = true;
            /* AVD service 50 (0x3200..0x32FF) */
            if (hv_avd_j804_ready() && off >= 0x3200UL && off < 0x3300UL)
                allowed = true;
            /* AVE service 51 (0x3300..0x33FF) */
            if (hv_ave_j804_ready() && off >= 0x3300UL && off < 0x3400UL)
                allowed = true;
            if (allowed) {
                if (write)
                    write32(addr, (u32)val[0]);
                else
                    val[0] = read32(addr);
                return true;
            }
        }
    }
    if (!write) {
        val[0] = 0;
        if (width > 3)
            val[1] = 0;
    }
    return true;
}

static bool borealis_pmgr2_psd_page1_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write,
                                          int width)
{
    UNUSED(ctx);
    u64 off = addr - J804_PMGR2_PSD_PAGE1;
    if (unified_gpu_armed && width == 2 && !(off & 3)) {
        u64 reg = off & 0xFFUL;
        /* GFX-ASC service 81 (0x1100..0x11FF) and GFX1-ASC service 82 (0x1200..0x12FF) */
        if ((reg == 0x80 || reg == 0x90 || reg == 0xBC) &&
            ((off >= 0x1100UL && off < 0x1200UL) || (off >= 0x1200UL && off < 0x1300UL))) {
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

static bool borealis_postoffice_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write,
                                     int width)
{
    if (hv_isp_j804_mbox_hook(ctx, addr, val, write, width))
        return true;

    u64 off = addr - J804_POSTOFFICE_PAGE;
    /* Unified GPU+DCP post-office windows:
     *   gfx  #1: [0x100, 0x180)
     *   gfx1 #2: [0x200, 0x280)
     *   dcp  #5: [0x500, 0x580)
     */
    bool in_slot = (off >= 0x100UL && off < 0x180UL) || (off >= 0x200UL && off < 0x280UL) ||
                   (off >= 0x500UL && off < 0x580UL);
    if (unified_gpu_armed && in_slot) {
        u64 reg = off & 0x7FUL;
        if (width == 4 && !(reg & 15)) {
            if (write) {
                asm volatile("stp %0, %1, [%2]"
                             :
                             : "r"(val[0]), "r"(val[1]), "r"(addr)
                             : "memory");
            } else {
                u64 lo = 0, hi = 0;
                asm volatile("ldp %0, %1, [%2]" : "=&r"(lo), "=&r"(hi) : "r"(addr) : "memory");
                val[0] = lo;
                val[1] = hi;
            }
            return true;
        }
        if (width == 2 && !(reg & 3)) {
            if (write)
                write32(addr, (u32)val[0]);
            else
                val[0] = read32(addr);
            return true;
        }
        if (width == 3 && !(reg & 7)) {
            if (write)
                write64(addr, val[0]);
            else
                val[0] = read64(addr);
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

bool hv_borealis_j804_postoffice_hooked(void)
{
    return unified_postoffice_hooked;
}

bool hv_borealis_j804_disp_tlbi_hvc(u64 regs[4])
{
    if (regs[0] != HV_WINDOWS_J804_DISP_TLBI_CALL)
        return false;

    s64 status = -1;
    if (unified_gpu_armed) {
        u64 stream = regs[1];
        u64 sid = regs[2];
        const char *path = NULL;
        u64 expected_sid = 0;
        if (stream == 0) {
            path = "/arm-io/dart-dcp";
            expected_sid = 23;
        } else if (stream == 1) {
            path = "/arm-io/dart-disp0";
            expected_sid = 16;
        } else if (stream == 2) {
            path = "/arm-io/dart-disp0";
            expected_sid = 0;
        }
        if (path && sid == expected_sid) {
            spin_lock(&disp_tlbi_lock);
            status = dart_gen3_tlbi_locked_adt(path, 0, (int)sid);
            spin_unlock(&disp_tlbi_lock);
        }
    }
    regs[0] = HV_WINDOWS_J804_DISP_TLBI_ACK;
    regs[1] = (u64)status;
    regs[2] = 0;
    regs[3] = 0;
    return true;
}

static bool borealis_pmgr_fpwm0_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write,
                                     int width)
{
    UNUSED(ctx);
    u64 off = addr - J804_PMGR_PAGE;

    if (off == J804_PMGR_PS_FPWM0_OFF && width == 2) {
        u64 pa = J804_PMGR_PAGE + J804_PMGR_PS_FPWM0_OFF;
        if (write)
            write32(pa, (u32)val[0]);
        else
            val[0] = read32(pa);
        return true;
    }

    if (hv_audio_j804_pmgr0_hook(ctx, addr, val, write, width))
        return true;

    /* Unified 4-tier J804 storage (ANS/APCIE_ST) and ATC USB/CIO PMGR domains (stride 0x20).
     * Keep Port 0 / ATC0 (Aura USB proxy) read-only:
     *   ATC{0,1,3}_COMMON       : +0x960 (RO), +0x980/+0x9A0 (RW)
     *   ATC{0,1,3}_{PCIE,CIO}   : +0xF60/+0xF80 (RO), +0xFA0..+0x1000 (RW)
     *   ATC{0,1,3}_CIO_{PCIE,USB}: +0x1300/+0x1320 (RO), +0x1340..+0x13A0 (RW) */
    if (width == 2 && !(off & 3)) {
        bool unified_ok = false;
        bool unified_ro = false;
        if (unified_ans_pmgr_armed && (off == 0x8A0UL || off == 0xEA0UL || off == 0x1280UL))
            unified_ok = true;
        if (unified_usb_pmgr_armed && !(off & 0x1fUL)) {
            if (off >= 0x960UL && off < 0x9C0UL) {
                unified_ok = true;
                if (off == 0x960UL)
                    unified_ro = true;
            } else if (off >= 0xF60UL && off < 0x1020UL) {
                unified_ok = true;
                if (off < 0xFA0UL)
                    unified_ro = true;
            } else if (off >= 0x1300UL && off < 0x13C0UL) {
                unified_ok = true;
                if (off < 0x1340UL)
                    unified_ro = true;
            }
        }
        if (unified_ok) {
            if (write) {
                if (!unified_ro)
                    write32(addr, (u32)val[0]);
            } else {
                val[0] = read32(addr);
            }
            return true;
        }
    }

    /* VENC_SYS (+0x760) and VENC_HME (+0xA20) for AppleAve */
    if (hv_ave_j804_ready() && width == 2 && (off == 0x760UL || off == 0xA20UL)) {
        if (write)
            write32(addr, (u32)val[0]);
        else
            val[0] = read32(addr);
        return true;
    }

    /* ANE0_SYS (+0x9E0) for AppleAne */
    if (hv_ane_j804_ready() && width == 2 && off == 0x9E0UL) {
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

static bool borealis_audio_gpio_standalone_hook(struct exc_info *ctx, u64 addr, u64 *val,
                                                bool write, int width)
{
    if (hv_audio_j804_gpio_hook(ctx, addr, val, write, width))
        return true;
    if (!write) {
        val[0] = 0;
        if (width > 3)
            val[1] = 0;
    }
    return true;
}

bool hv_borealis_j804_media_caps_hvc(u64 regs[4])
{
    if (regs[0] != HV_WINDOWS_J804_MEDIA_CAPS_CALL)
        return false;

    u64 caps = 0;
    if (hv_audio_j804_ready() || hv_audio_j813_ready())
        caps |= 1ULL;
    if (hv_isp_j804_ready())
        caps |= 2ULL;
    if (hv_sep_j804_ready())
        caps |= 4ULL;
    if (hv_sdxc_j804_ready())
        caps |= 8ULL;
    if (hv_ane_j804_ready())
        caps |= (1ULL << 4);
    if (hv_avd_j804_ready())
        caps |= (1ULL << 5);
    if (hv_ave_j804_ready())
        caps |= (1ULL << 6);

    regs[0] = HV_WINDOWS_J804_MEDIA_CAPS_ACK;
    regs[1] = caps;
    regs[2] = 0;
    regs[3] = 0;
    return true;
}

int hv_borealis_j804_prepare(void)
{
    if (chip_id != T8152 || board_id != J804_BOARD_ID || !hv_t8152_policy_armed())
        return 0;
    if (borealis_prepared)
        return 0;

    static const struct {
        u64 base;
        u64 size;
        const char *name;
    } regions[] = {
        {J804_SMC_ASC_BASE, J804_SMC_ASC_SIZE, "Borealis SMC ASC (NTAS0052)"},
        {J804_SMC_SRAM_BASE, J804_SMC_SRAM_SIZE, "Borealis SMC SRAM (NTAS0052)"},
        {J804_SMC_MBOX_BASE, J804_SMC_MBOX_SIZE, "Borealis SMC mailbox (NTAS0052)"},
        {J804_FPWM0_BASE, J804_FPWM0_SIZE, "Borealis KBL fpwm0 (NTAS0051)"},
    };

    for (unsigned int i = 0; i < ARRAY_SIZE(regions); i++) {
        if (hv_t8152_borealis_mmio_allow(regions[i].base, regions[i].size, regions[i].name) < 0)
            return -1;
    }

    if (hv_map_hook(J804_PMGR_PAGE, borealis_pmgr_fpwm0_hook, J804_PMGR_PAGE_SIZE) < 0) {
        printf("HV: T8152: Borealis PMGR PS_FPWM0 hook failed at 0x%lx\n", J804_PMGR_PAGE);
        return -1;
    }

    if (hv_audio_j804_prepare() < 0)
        return -1;

    if (hv_audio_j804_ready() && !hv_j804_n1_prepared()) {
        if (hv_map_hook(0x31A000000UL, borealis_audio_gpio_standalone_hook, 0x4000UL) < 0) {
            printf("HV: T8152: Borealis Audio standalone GPIO0 hook failed\n");
            return -1;
        }
    }

    if (hv_isp_j804_prepare() < 0)
        return -1;

    if (hv_sep_j804_prepare() < 0)
        return -1;

    if (hv_sdxc_j804_prepare() < 0)
        return -1;

    if (hv_avd_j804_prepare() < 0)
        return -1;

    if (hv_ave_j804_prepare() < 0)
        return -1;

    if (hv_ane_j804_prepare() < 0)
        return -1;

    if (hv_ave_j804_ready()) {
        if (hv_map_hook(J804_PMGR_VENC_SUB_PAGE, borealis_pmgr_venc_sub_hook,
                        J804_PMGR_VENC_SUB_SIZE) < 0) {
            printf("HV: T8152: Borealis VENC sub-domain PMGR hook failed at 0x%lx\n",
                   J804_PMGR_VENC_SUB_PAGE);
            return -1;
        }
    }

    if (hv_ane_j804_ready()) {
        if (hv_map_hook(J804_PMGR_ANE_SUB_PAGE, borealis_pmgr_ane_sub_hook,
                        J804_PMGR_ANE_SUB_SIZE) < 0) {
            printf("HV: T8152: Borealis ANE sub-domain PMGR hook failed at 0x%lx\n",
                   J804_PMGR_ANE_SUB_PAGE);
            return -1;
        }
    }

    if (hv_isp_j804_ready() || hv_avd_j804_ready() || hv_ave_j804_ready() || hv_ane_j804_ready() ||
        unified_gpu_armed) {
        if (hv_map_hook(J804_PMGR2_PSD_PAGE, borealis_pmgr2_psd_hook, J804_PMGR2_PSD_SIZE) < 0) {
            printf("HV: T8152: Borealis PMGR2 PSD hook failed at 0x%lx\n", J804_PMGR2_PSD_PAGE);
            return -1;
        }
    }

    borealis_prepared = true;
    printf("HV: T8152: Borealis SMC/KBL/Audio/ISP/SEP/SDXC/AVD/AVE/ANE pass-through ready "
           "(PMGR hook 0x%lx+0x%lx)\n",
           J804_PMGR_PAGE, J804_PMGR_PS_FPWM0_OFF);
    return 0;
}

static int borealis_j804_map_inherited_dart_tables(u64 dart_base, u32 sid, u64 dram_lo,
                                                   u64 dram_hi, u64 *seen, unsigned int *seen_n,
                                                   unsigned int seen_cap)
{
    u32 ttbr = read32(dart_base + 0x1400UL + 4UL * sid);
    if (!(ttbr & 1U))
        return 0;
    u64 root_pa = ((u64)(ttbr & 0x3FFFFFFCU) >> 2) << 14;
    if (!root_pa)
        return 0;

    bool have_root = false;
    for (unsigned int i = 0; i < *seen_n; i++)
        if (seen[i] == root_pa)
            have_root = true;
    if (!have_root) {
        if (*seen_n >= seen_cap)
            return -1;
        seen[(*seen_n)++] = root_pa;
        if (hv_t8152_gpu_fw_allow(root_pa, SZ_16K, false, dram_lo, dram_hi,
                                  "J804 inherited display DART root") < 0 ||
            hv_map_hw(root_pa, root_pa, SZ_16K) < 0)
            return -1;
    }

    const u64 *root = (const u64 *)root_pa;
    for (unsigned int idx = 0; idx < 2048; idx++) {
        u64 pte = root[idx];
        if (!(pte & 1ULL))
            continue;
        u64 leaf_pa = ((pte & GENMASK(37, 10)) >> 10) << 14;
        if (!leaf_pa)
            continue;
        bool have_leaf = false;
        for (unsigned int i = 0; i < *seen_n; i++)
            if (seen[i] == leaf_pa)
                have_leaf = true;
        if (have_leaf)
            continue;
        if (*seen_n >= seen_cap)
            return -1;
        seen[(*seen_n)++] = leaf_pa;
        if (hv_t8152_gpu_fw_allow(leaf_pa, SZ_16K, true, dram_lo, dram_hi,
                                  "J804 inherited display DART L2") < 0 ||
            hv_map_hw_ro(leaf_pa, leaf_pa, SZ_16K) < 0)
            return -1;
    }
    return 0;
}

static int borealis_j804_allow_sgx_carved(u64 sgx_base, u64 sgx_size)
{
    int armio = adt_path_offset(adt, "/arm-io");
    if (armio < 0)
        return -1;

    u64 sgx_end = sgx_base + sgx_size;
    struct {
        u64 start, end;
    } holes[64];
    unsigned int nholes = 0;

    /* Collect every non-GPU /arm-io reg overlapping [sgx_base, sgx_end) — most notably
     * /arm-io/pmgr-child (+0xd10000, +0xe80000..+0xeb0000, +0xec0000) and error-handler —
     * rounded outward to 16 KiB pages to match hv_t8152.c's denylist entries. */
    int child = armio;
    ADT_FOREACH_CHILD(adt, child)
    {
        const char *name = adt_get_name(adt, child);
        if (!name || !strcmp(name, "sgx") || !strcmp(name, "gfx-asc") || !strcmp(name, "gfx1-asc"))
            continue;
        int path[3] = {armio, child, 0};
        for (int idx = 0; idx < 1024; idx++) {
            u64 b, s;
            if (adt_get_reg(adt, path, "reg", idx, &b, &s) < 0)
                break;
            if (!s || b > UINT64_MAX - s)
                continue;
            u64 h0 = ALIGN_DOWN(b, SZ_16K);
            u64 h1 = ALIGN_UP(b + s, SZ_16K);
            if (h1 < h0 || h1 <= sgx_base || h0 >= sgx_end)
                continue;
            if (h0 < sgx_base)
                h0 = sgx_base;
            if (h1 > sgx_end)
                h1 = sgx_end;
            if (nholes >= ARRAY_SIZE(holes)) {
                printf("HV: T8152: too many foreign ranges inside SGX window\n");
                return -1;
            }
            holes[nholes].start = h0;
            holes[nholes].end = h1;
            nholes++;
        }
    }

    /* Sort by start and coalesce overlapping/adjacent holes. */
    for (unsigned int i = 1; i < nholes; i++) {
        u64 s = holes[i].start, e = holes[i].end;
        unsigned int j = i;
        while (j > 0 && holes[j - 1].start > s) {
            holes[j] = holes[j - 1];
            j--;
        }
        holes[j].start = s;
        holes[j].end = e;
    }
    unsigned int merged = 0;
    for (unsigned int i = 0; i < nholes; i++) {
        if (merged > 0 && holes[i].start <= holes[merged - 1].end) {
            if (holes[i].end > holes[merged - 1].end)
                holes[merged - 1].end = holes[i].end;
        } else {
            holes[merged++] = holes[i];
        }
    }

    bool boot_ctrl_in_hole = false;
    u64 cur = sgx_base;
    for (unsigned int i = 0; i < merged; i++) {
        if (holes[i].start <= J804_SGX_BOOT_CTRL_PAGE &&
            holes[i].end >= J804_SGX_BOOT_CTRL_PAGE + J804_SGX_BOOT_CTRL_SIZE)
            boot_ctrl_in_hole = true;
        if (cur < holes[i].start) {
            if (hv_t8152_unified_mmio_allow(cur, holes[i].start - cur,
                                            "Unified G18G SGX (AURA8151)") < 0)
                return -1;
        }
        cur = holes[i].end;
    }
    if (cur < sgx_end) {
        if (hv_t8152_unified_mmio_allow(cur, sgx_end - cur, "Unified G18G SGX (AURA8151)") < 0)
            return -1;
    }

    if (boot_ctrl_in_hole) {
        if (hv_map_hook(J804_SGX_BOOT_CTRL_PAGE, borealis_sgx_boot_ctrl_hook,
                        J804_SGX_BOOT_CTRL_SIZE) < 0) {
            printf("HV: T8152: Unified SGX boot-control hook failed at 0x%lx\n",
                   J804_SGX_BOOT_CTRL_PAGE);
            return -1;
        }
    }
    return 0;
}

static int borealis_j804_prepare_gpu_disp(void)
{
    int chosen = adt_path_offset(adt, "/chosen");
    int sgx_node = adt_path_offset(adt, "/arm-io/sgx");
    int gfx_node = adt_path_offset(adt, "/arm-io/gfx-asc");
    int gfx1_node = adt_path_offset(adt, "/arm-io/gfx1-asc");
    u64 dram_base = 0, dram_size = 0;
    if (chosen < 0 || sgx_node < 0 || gfx_node < 0 || gfx1_node < 0 ||
        ADT_GETPROP(adt, chosen, "dram-base", &dram_base) != sizeof(dram_base) ||
        ADT_GETPROP(adt, chosen, "dram-size", &dram_size) != sizeof(dram_size)) {
        printf("HV: T8152: unified GPU+Display skipped (missing ADT nodes or DRAM range)\n");
        return 0;
    }

    if (borealis_j804_allow_sgx_carved(J804_SGX_BASE, J804_SGX_SIZE) < 0)
        return -1;

    static const struct {
        u64 base, size;
        const char *name;
    } mmio_regions[] = {
        {0x582600000UL, 0x74000UL, "Unified G18G GFX-ASC (AURA8151)"},
        {0x582E00000UL, 0x74000UL, "Unified G18G GFX1-ASC (AURA8151)"},
        {0x284000000UL, 0xD14000UL, "Unified J804 disp-0 (AURA8151)"},
        {0x286240000UL, 0x10000UL, "Unified J804 disp-1 (AURA8151)"},
        {0x286300000UL, 0xC000UL, "Unified J804 dart-disp0 (AURA8151)"},
        {0x286340000UL, 0x20000UL, "Unified J804 dart-dcp (AURA8151)"},
        {0x2863AC000UL, 0x4000UL, "Unified J804 disp-2 (AURA8151)"},
        {0x286800000UL, 0x7F4000UL, "Unified J804 disp-3/DCP (AURA8151)"},
        {0x302800000UL, 0x1D4000UL, "Unified J804 disp-4 (AURA8151)"},
    };
    for (unsigned int i = 0; i < ARRAY_SIZE(mmio_regions); i++) {
        if (hv_t8152_unified_mmio_allow(mmio_regions[i].base, mmio_regions[i].size,
                                        mmio_regions[i].name) < 0)
            return -1;
    }

    /* Keep GFX/GFX1 __TEXT strictly denied from Stage-2. */
    const int asc_nodes[2] = {gfx_node, gfx1_node};
    const char *asc_names[2] = {"G18G GFX __TEXT", "G18G GFX1 __TEXT"};
    for (int i = 0; i < 2; i++) {
        u32 sr_len = 0;
        const struct adt_segment_ranges *segs =
            adt_getprop(adt, asc_nodes[i], "segment-ranges", &sr_len);
        if (segs && sr_len >= sizeof(*segs) && segs[0].phys && segs[0].size) {
            u64 sz = ALIGN_UP((u64)segs[0].size, SZ_16K);
            if (hv_t8152_gpu_deny(segs[0].phys, segs[0].phys + sz, asc_names[i]) < 0)
                return -1;
        }
    }

    /* Admit & identity-map the 6 iBoot G18G carveouts (4 UAT + 2 __DATA). */
    static const struct {
        const char *base_prop;
        const char *size_prop;
        const char *label;
        bool read_only;
    } fw_regions[] = {
        {"gfx-handoff-base", "gfx-handoff-size", "G18G gfx-handoff", false},
        {"gpu-region-base", "gpu-region-size", "G18G gpu-region", false},
        {"gfx-shared-region-base", "gfx-shared-region-size", "G18G gfx-shared-region", false},
        {"gfx-shared-l2-region-base", "gfx-shared-l2-region-size", "G18G gfx-shared-l2", false},
        {"gfx-data-base", "gfx-data-size", "G18G gfx-data", true},
        {"gfx1-data-base", "gfx1-data-size", "G18G gfx1-data", true},
    };
    for (unsigned int i = 0; i < ARRAY_SIZE(fw_regions); i++) {
        u64 rbase = 0, rsize = 0;
        if (ADT_GETPROP(adt, sgx_node, fw_regions[i].base_prop, &rbase) != sizeof(rbase) ||
            ADT_GETPROP(adt, sgx_node, fw_regions[i].size_prop, &rsize) != sizeof(rsize)) {
            printf("HV: T8152: missing /arm-io/sgx/%s\n", fw_regions[i].base_prop);
            return -1;
        }
        if (hv_t8152_gpu_fw_allow(rbase, rsize, fw_regions[i].read_only, dram_base,
                                  dram_base + dram_size, fw_regions[i].label) < 0 ||
            (fw_regions[i].read_only ? hv_map_hw_ro(rbase, rbase, rsize) :
                                       hv_map_hw(rbase, rbase, rsize)) < 0)
            return -1;
    }

    /* Expose inherited Gen3 display DART root + L2 tables for AppleDisplay adoption. */
    u64 dart_seen[32];
    unsigned int dart_seen_n = 0;
    if (borealis_j804_map_inherited_dart_tables(0x286340000UL, 23U, dram_base,
                                                dram_base + dram_size, dart_seen, &dart_seen_n,
                                                ARRAY_SIZE(dart_seen)) < 0 ||
        borealis_j804_map_inherited_dart_tables(0x286300000UL, 0U, dram_base, dram_base + dram_size,
                                                dart_seen, &dart_seen_n, ARRAY_SIZE(dart_seen)) <
            0 ||
        borealis_j804_map_inherited_dart_tables(0x286300000UL, 16U, dram_base,
                                                dram_base + dram_size, dart_seen, &dart_seen_n,
                                                ARRAY_SIZE(dart_seen)) < 0)
        return -1;

    if (hv_map_hook(J804_POSTOFFICE_PAGE, borealis_postoffice_hook, J804_POSTOFFICE_SIZE) < 0) {
        printf("HV: T8152: Unified post-office hook failed at 0x%lx\n", J804_POSTOFFICE_PAGE);
        return -1;
    }
    unified_postoffice_hooked = true;

    if (hv_map_hook(J804_PMGR2_PSD_PAGE1, borealis_pmgr2_psd_page1_hook, J804_PMGR2_PSD_SIZE) < 0) {
        printf("HV: T8152: Unified PMGR2 PSD page 1 hook failed at 0x%lx\n", J804_PMGR2_PSD_PAGE1);
        return -1;
    }
    unified_gpu_armed = true;
    printf("HV: T8152: unified G18G GPU+Display Stage-2 ready (%u inherited DART table pages)\n",
           dart_seen_n);
    return 0;
}

int hv_borealis_j804_unified_prepare(bool allow_ans, bool allow_usb, bool allow_cpufreq,
                                     bool allow_gpu_disp)
{
    if (chip_id != T8152 || board_id != J804_BOARD_ID || !hv_t8152_policy_armed())
        return 0;

    if (allow_ans) {
        static const struct {
            u64 base, size;
            const char *name;
        } ans_regions[] = {
            {0x321600000UL, 0x74000UL, "Unified ANS ASC (NTAS2004)"},
            {0x316010000UL, 0x4000UL, "Unified ANS post-office mbox"},
            {0x325C50000UL, 0xC000UL, "Unified SART-ANS v4"},
            {0x325CC0000UL, 0x60000UL, "Unified ANS NVMe + NVMMU"},
        };
        for (unsigned int i = 0; i < ARRAY_SIZE(ans_regions); i++) {
            if (hv_t8152_unified_mmio_allow(ans_regions[i].base, ans_regions[i].size,
                                            ans_regions[i].name) < 0)
                return -1;
        }
        unified_ans_pmgr_armed = true;
    }

    if (allow_usb) {
        static const struct {
            u64 base, size;
            const char *name;
        } usb_regions[] = {
            {0x308908000UL, 0x4000UL, "Unified NUB SPMI A0"},
            {0x308A08000UL, 0x4000UL, "Unified NUB SPMI A1"},
            {0x310824000UL, 0x4000UL, "Unified AOP GPIO0 (USB4)"},
            {0x408000000UL, 0x3C00000UL, "Unified ATC1 (USB-C/USB4 port 1)"},
            {0x40C000000UL, 0x40000UL, "Unified apciec1 + dart-apciec1 (AURA8159)"},
            {0x410000000UL, 0x3C00000UL, "Unified ATC3 (USB-C/USB4 port 3)"},
            {0x414000000UL, 0x40000UL, "Unified apciec3 + dart-apciec3 (AURA8159)"},
            {0x1C60000000UL, 0x10000000UL, "Unified apciec1 ECAM"},
            {0x1C80000000UL, 0x10000000UL, "Unified apciec3 ECAM"},
        };
        for (unsigned int i = 0; i < ARRAY_SIZE(usb_regions); i++) {
            if (hv_t8152_unified_mmio_allow(usb_regions[i].base, usb_regions[i].size,
                                            usb_regions[i].name) < 0)
                return -1;
        }
        if (hv_map_hook(J804_CIO_RESET_PAGE, borealis_cio_reset_hook, J804_CIO_RESET_SIZE) < 0) {
            printf("HV: T8152: Unified CIO reset hook failed at 0x%lx\n", J804_CIO_RESET_PAGE);
            return -1;
        }
        if (hv_map_hook(J804_NUB_USBC_PMGR_PAGE, borealis_nub_usbc_pmgr_hook,
                        J804_NUB_USBC_PMGR_SIZE) < 0) {
            printf("HV: T8152: Unified NUB USBC PMGR hook failed at 0x%lx\n",
                   J804_NUB_USBC_PMGR_PAGE);
            return -1;
        }
        unified_usb_pmgr_armed = true;
    }

    if (allow_cpufreq) {
        if (hv_t8152_unified_mmio_allow(0x210E20000UL, 0x4000UL, "Unified E-cluster DVFS") < 0 ||
            hv_t8152_unified_mmio_allow(0x211E20000UL, 0x4000UL, "Unified P+M-cluster DVFS") < 0)
            return -1;
    }

    if (allow_gpu_disp) {
        if (borealis_j804_prepare_gpu_disp() < 0)
            return -1;
    }

    printf("HV: T8152: unified direct pass-through ready (ans=%d usb=%d cpufreq=%d gpu_disp=%d)\n",
           (int)allow_ans, (int)allow_usb, (int)allow_cpufreq, (int)allow_gpu_disp);
    return 0;
}
