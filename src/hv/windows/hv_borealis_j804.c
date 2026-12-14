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
#include "soc.h"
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

#define J804_PMGR2_PSD_PAGE 0x303A10000UL
#define J804_PMGR2_PSD_SIZE 0x4000UL

#define J804_NUB_USBC_PMGR_PAGE 0x308290000UL
#define J804_NUB_USBC_PMGR_SIZE 0x4000UL

static bool borealis_prepared;
static bool unified_ans_pmgr_armed;
static bool unified_usb_pmgr_armed;

static bool borealis_nub_usbc_pmgr_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write,
                                        int width)
{
    UNUSED(ctx);
    u64 off = addr - J804_NUB_USBC_PMGR_PAGE;
    /* ATC0..3_USB_AON / ATC0..3_USB power states (+0x100..+0x1FC, stride 0x20). */
    if (unified_usb_pmgr_armed && width == 2 && off >= 0x100UL && off < 0x200UL && !(off & 0x1fUL)) {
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

    /* Unified 4-tier J804 storage (ANS/APCIE_ST) and ATC USB/CIO PMGR domains (stride 0x20). */
    if (width == 2 && !(off & 3)) {
        bool unified_ok = false;
        if (unified_ans_pmgr_armed && (off == 0x8A0UL || off == 0xEA0UL || off == 0x1280UL))
            unified_ok = true;
        if (unified_usb_pmgr_armed &&
            ((off >= 0x960UL && off < 0x9C0UL) || (off >= 0xF60UL && off < 0x1020UL) ||
             (off >= 0x1300UL && off < 0x13C0UL)) &&
            !(off & 0x1fUL))
            unified_ok = true;
        if (unified_ok) {
            if (write)
                write32(addr, (u32)val[0]);
            else
                val[0] = read32(addr);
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

    if (hv_isp_j804_ready() || hv_avd_j804_ready() || hv_ave_j804_ready() || hv_ane_j804_ready()) {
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

int hv_borealis_j804_unified_prepare(bool allow_ans, bool allow_usb, bool allow_cpufreq)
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
            {0x300780000UL, 0x4000UL, "Unified CIO reset"},
            {0x408000000UL, 0x3C00000UL, "Unified ATC1 (USB-C/USB4 port 1)"},
            {0x410000000UL, 0x3C00000UL, "Unified ATC3 (USB-C/USB4 port 3)"},
            {0x1C60000000UL, 0x10000000UL, "Unified apciec1 ECAM"},
            {0x1C80000000UL, 0x10000000UL, "Unified apciec3 ECAM"},
        };
        for (unsigned int i = 0; i < ARRAY_SIZE(usb_regions); i++) {
            if (hv_t8152_unified_mmio_allow(usb_regions[i].base, usb_regions[i].size,
                                            usb_regions[i].name) < 0)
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

    printf("HV: T8152: unified direct pass-through ready (ans=%d usb=%d cpufreq=%d)\n",
           (int)allow_ans, (int)allow_usb, (int)allow_cpufreq);
    return 0;
}
