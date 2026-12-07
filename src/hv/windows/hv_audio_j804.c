/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * J804 (T8152, board_id 0x22) Borealis Audio EL2 Stage-2 pass-through and
 * dart-sbr SID 0/1/39/42 arena mapping.
 *
 * Security & safety invariants:
 *   - dart-sbr (0x318100000) stays strictly EL2-owned (shared with EL2 MTP
 *     SID 4). Existing iBoot roots (TCR=9) are adopted without reset, and
 *     only vacant root slots 17 (SIDs 0/39/42 -> 0x110_0000_0000) and 32
 *     (SID 1 -> 0x200_0000_0000) are populated to map a single 16 MiB
 *     Audio DMA arena.
 *   - Shared PMGR G1 page (0x308284000) is hooked to forward ONLY:
 *       +0x3C0 AUDIO_BASE_NS_A (RO)
 *       +0x4E0 AUDIO_LEAP_S_A  (RW)
 *       +0x560 AUDIO_LEAP_RX2  (RW)
 *     Firmware-owned AOP/AUDIO parents are never exposed.
 *   - Shared PMGR G0 page (0x300700000) forwards ONLY +0x840 ps_sio (RO),
 *     +0xCC0 ps_i2c1 (RW), +0xD00 ps_i2c3 (RW) alongside KBL +0xC40.
 *   - Shared pinctrl_ap page (0x31A000000) forwards ONLY explicit audio pins
 *     166/192/193 (RO), 202 (RW SDZ), 203 (RO), 204 (RW CS42L84 reset);
 *     reserved faulting pins (78, 140, 141, 198, 208) remain unreachable.
 *   - Speaker amp safety metadata (24-byte bop-config, speaker-config,
 *     amp-tx-zd-config, speaker-id) is copied from live ADT into the RO
 *     handoff page at 0xF70008000.
 */

#include "hv_audio_j804.h"
#include "adt.h"
#include "cpu_regs.h"
#include "dart.h"
#include "exception.h"
#include "hv.h"
#include "hv_t8152.h"
#include "malloc.h"
#include "memory.h"
#include "mtp_bringup.h"
#include "mtp_dart_t8152.h"
#include "soc.h"
#include "string.h"
#include "utils.h"

#define J804_BOARD_ID 0x22

#define J804_SBR_DART_BASE     0x318100000UL
#define J804_SBR_DART_TLBI_AP  0x200000780UL
#define J804_SBR_DART_ROUTE    0x4604UL

static inline void sbr_gen3_tlbi_sid(u32 sid)
{
    u64 route = (u64)(read32(J804_SBR_DART_BASE + J804_SBR_DART_ROUTE) & 0xFU);
    u64 lo = BIT(60) | (route << 56) | ((u64)sid << 48);
    u64 hi = 0;
    dma_wmb();
    asm volatile("stp %0, %1, [%2]\n"
                 "dsb ish\n"
                 ".inst 0xd50881bf\n" /* tlbi vale1os, xzr */
                 "dsb osh\n"
                 :
                 : "r"(lo), "r"(hi), "r"(J804_SBR_DART_TLBI_AP)
                 : "memory");
}

#define J804_AUDIO_DVA_SID0 0x11000000000ULL /* slot 17 */
#define J804_AUDIO_DVA_SID1 0x20000000000ULL /* slot 32 */
#define J804_AUDIO_SLOT_0   17U
#define J804_AUDIO_SLOT_1   32U

#define J804_AOP_ASC_BASE        0x310600000UL
#define J804_AOP_ASC_SIZE        0x4000UL
#define J804_AOP_MBOX_PAGE       0x310740000UL
#define J804_AOP_MBOX_PAGE_SIZE  0x4000UL
#define J804_AOP_SMBOX_PAGE      0x350750000UL
#define J804_AOP_SMBOX_PAGE_SIZE 0x4000UL
#define J804_ADMAC_LEAP_BASE     0x353100000UL
#define J804_ADMAC_LEAP_SIZE     0xA4000UL
#define J804_ADMAC_BASE_NS_BASE  0x313900000UL
#define J804_ADMAC_BASE_NS_SIZE  0xB4000UL
#define J804_I2C1_BASE           0x331014000UL
#define J804_I2C1_SIZE           0x4000UL
#define J804_I2C3_BASE           0x33101C000UL
#define J804_I2C3_SIZE           0x4000UL

#define J804_PMGR_G0_PAGE        0x300700000UL
#define J804_PMGR_G0_PS_SIO_OFF  0x840UL
#define J804_PMGR_G0_PS_I2C1_OFF 0xCC0UL
#define J804_PMGR_G0_PS_I2C3_OFF 0xD00UL

#define J804_PMGR_G1_PAGE       0x308284000UL
#define J804_PMGR_G1_PAGE_SIZE  0x4000UL
#define J804_PMGR_G1_BASE_NS_A  0x3C0UL /* RO check */
#define J804_PMGR_G1_LEAP_S_A   0x4E0UL /* RW */
#define J804_PMGR_G1_LEAP_RX2   0x560UL /* RW */

#define J804_GPIO0_PAGE 0x31A000000UL

static bool audio_prepared;
static struct j804_audio_handoff audio_handoff;

bool hv_audio_j804_ready(void)
{
    return audio_prepared;
}

static bool safe_read32(u64 pa, u32 *out)
{
    enum exc_guard_t saved = exc_guard;
    int before = exc_count;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    u32 v = read32(pa);
    sysop("dsb sy");
    sysop("isb");
    exc_guard = saved;
    if (exc_count != before)
        return false;
    *out = v;
    return true;
}

static bool audio_pmgr_g1_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    u64 off = addr - J804_PMGR_G1_PAGE;

    if (width == 2) {
        if (off == J804_PMGR_G1_LEAP_S_A || off == J804_PMGR_G1_LEAP_RX2) {
            u64 pa = J804_PMGR_G1_PAGE + off;
            if (write)
                write32(pa, (u32)val[0]);
            else
                val[0] = read32(pa);
            return true;
        }
        if (off == J804_PMGR_G1_BASE_NS_A && !write) {
            val[0] = read32(J804_PMGR_G1_PAGE + off);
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

bool hv_audio_j804_pmgr0_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    if (!audio_prepared || width != 2)
        return false;

    u64 off = addr - J804_PMGR_G0_PAGE;
    if (off == J804_PMGR_G0_PS_I2C1_OFF || off == J804_PMGR_G0_PS_I2C3_OFF) {
        u64 pa = J804_PMGR_G0_PAGE + off;
        if (write)
            write32(pa, (u32)val[0]);
        else
            val[0] = read32(pa);
        return true;
    }
    if (off == J804_PMGR_G0_PS_SIO_OFF && !write) {
        val[0] = read32(J804_PMGR_G0_PAGE + off);
        return true;
    }
    return false;
}

bool hv_audio_j804_gpio_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    if (!audio_prepared || width != 2)
        return false;

    u64 off = addr - J804_GPIO0_PAGE;
    if (off & 3)
        return false;
    u32 pin = (u32)(off >> 2);

    /* Explicit audio pins only (never touch faulting pins 78, 140, 141, 198, 208). */
    bool rw_pin = (pin == 202 || pin == 204); /* 202: amp SDZ, 204: CS42L84 reset */
    bool ro_pin = (pin == 166 || pin == 192 || pin == 193 || pin == 203);
    if (!rw_pin && !ro_pin)
        return false;

    u64 pa = J804_GPIO0_PAGE + off;
    if (write) {
        if (rw_pin)
            write32(pa, (u32)val[0]);
        return true;
    }
    val[0] = read32(pa);
    return true;
}

/*
 * Adopt iBoot's 4-level TCR=9 roots for dart-sbr SIDs {0, 1, 39, 42} and link
 * one shared L2->L3 page-table pair mapping the 16 MiB Audio DMA arena.
 */
static int audio_map_dart_sbr(u64 arena_pa, u64 arena_size)
{
    if (arena_size != HV_AUDIO_ARENA_SIZE || (arena_pa & (MTP_DART_PAGE - 1)))
        return -1;

    u64 *l2 = memalign(MTP_DART_PAGE, MTP_DART_PAGE);
    u64 *l3 = memalign(MTP_DART_PAGE, MTP_DART_PAGE);
    if (!l2 || !l3) {
        printf("HV: T8152 Audio: cannot allocate dart-sbr L2/L3 tables\n");
        return -1;
    }
    memset(l2, 0, MTP_DART_PAGE);
    memset(l3, 0, MTP_DART_PAGE);

    u32 pages = (u32)(arena_size / MTP_DART_PAGE); /* 1024 pages = 16 MiB */
    for (u32 i = 0; i < pages; i++)
        l3[i] = mtp_dart_leaf_pte(arena_pa + (u64)i * MTP_DART_PAGE);
    l2[0] = mtp_dart_table_pte((u64)l3);

    dc_cvac_range(l3, MTP_DART_PAGE);
    dc_cvac_range(l2, MTP_DART_PAGE);
    sysop("dsb sy");

    static const struct {
        u32 sid;
        u32 slot;
    } streams[] = {
        {0, J804_AUDIO_SLOT_0},
        {1, J804_AUDIO_SLOT_1},
        {39, J804_AUDIO_SLOT_0},
        {42, J804_AUDIO_SLOT_0},
    };

    u64 roots[ARRAY_SIZE(streams)];
    u64 map_hi = ram_base + mem_size_actual;

    /* Validate every stream BEFORE writing any root slot. */
    for (unsigned int i = 0; i < ARRAY_SIZE(streams); i++) {
        u32 sid = streams[i].sid;
        u32 tcr = 0, ttbr = 0;
        if (!safe_read32(J804_SBR_DART_BASE + 0x1000 + 4 * sid, &tcr) ||
            !safe_read32(J804_SBR_DART_BASE + 0x1400 + 4 * sid, &ttbr)) {
            printf("HV: T8152 Audio: dart-sbr SID %u reg read faulted\n", sid);
            return -1;
        }
        if (tcr != MTP_T8152_TCR || !(ttbr & MTP_T8152_TTBR_VALID)) {
            printf("HV: T8152 Audio: dart-sbr SID %u unexpected TCR=0x%x TTBR=0x%x\n", sid, tcr,
                   ttbr);
            return -1;
        }
        u64 root = (u64)(ttbr & MTP_T8152_TTBR_ADDR) << 12;
        if ((root & (MTP_DART_PAGE - 1)) ||
            !hv_t8152_carrier_ram(root, root + MTP_DART_PAGE, ram_base, map_hi)) {
            printf("HV: T8152 Audio: dart-sbr SID %u root 0x%lx rejected by carrier RAM check\n", sid,
                   root);
            return -1;
        }
        u64 entry_pa = root + 8ULL * streams[i].slot;
        dc_civac_range((void *)entry_pa, 8);
        u64 cur = *(volatile u64 *)entry_pa;
        if (cur & MTP_DART_VALID) {
            printf("HV: T8152 Audio: dart-sbr SID %u slot %u already populated (0x%lx)\n", sid,
                   streams[i].slot, cur);
            return -1;
        }
        roots[i] = root;
    }

    u64 l2_pte = mtp_dart_table_pte((u64)l2);
    for (unsigned int i = 0; i < ARRAY_SIZE(streams); i++) {
        u64 entry_pa = roots[i] + 8ULL * streams[i].slot;
        *(volatile u64 *)entry_pa = l2_pte;
        dc_cvac_range((void *)entry_pa, 8);
    }
    sysop("dsb sy");

    for (unsigned int i = 0; i < ARRAY_SIZE(streams); i++) {
        sbr_gen3_tlbi_sid(streams[i].sid);
    }

    printf("HV: T8152 Audio: dart-sbr SIDs {0,1,39,42} mapped 16 MiB arena PA 0x%lx "
           "(SID0/39/42->0x%llx, SID1->0x%llx)\n",
           arena_pa, (unsigned long long)J804_AUDIO_DVA_SID0,
           (unsigned long long)J804_AUDIO_DVA_SID1);
    return 0;
}

static u32 le32_unaligned(const u8 *p)
{
    return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24);
}

static bool extract_aop_loc0_cal(int node, const char *prop_name, struct j804_aop_cal_slot *out)
{
    u32 prop_len = 0;
    const u8 *prop = adt_getprop(adt, node, prop_name, &prop_len);
    if (!prop || prop_len < 4 || prop[3] != 1U)
        return false;

    u32 count = prop[2];
    u32 at = 4U;
    for (u32 i = 0; i < count; i++) {
        if (at + 8U > prop_len)
            return false;
        u32 loc = le32_unaligned(prop + at);
        u32 len = le32_unaligned(prop + at + 4U);
        if (len > prop_len - (at + 8U))
            return false;
        if (loc == 0U) {
            if (len == 0U || len > J804_AOP_CAL_MAX_BYTES)
                return false;
            memcpy(out->data, prop + at + 8U, len);
            out->len = len;
            return true;
        }
        at += 8U + len;
    }
    return false;
}

static void audio_populate_adt_metadata(void)
{
    int spk = adt_path_offset(adt, "/arm-io/i2c3/audio-speaker");
    if (spk >= 0) {
        u32 len = 0;
        const u8 *bop = adt_getprop(adt, spk, "bop-config", &len);
        if (bop && len == sizeof(audio_handoff.bop_config)) {
            memcpy(audio_handoff.bop_config, bop, len);
            audio_handoff.flags |= J804_AUDIO_FLAG_BOP_VALID;
        }
        const u8 *zd = adt_getprop(adt, spk, "amp-tx-zd-config", &len);
        if (zd && len == sizeof(audio_handoff.amp_tx_zd))
            memcpy(audio_handoff.amp_tx_zd, zd, len);
        const u8 *sc = adt_getprop(adt, spk, "speaker-config", &len);
        if (sc && len > 0 && len <= sizeof(audio_handoff.speaker_config)) {
            memcpy(audio_handoff.speaker_config, sc, len);
            audio_handoff.speaker_config_len = len;
        }
    }

    /* Copy AOP accelerometer & gyrometer factory calibration blobs for AppleAopSensors. */
    static const char *const accel_props[3] = {
        "accel-range-intr-cal",
        "accel-nominal-extr-cal",
        "accel-range-extr-cal",
    };
    static const char *const gyro_props[3] = {
        "gyro-range-intr-cal",
        "gyro-nominal-extr-cal",
        "gyro-range-extr-cal",
    };
    int accel_node = adt_path_offset(adt, "/arm-io/aop/iop-aop-nub/accel");
    if (accel_node >= 0) {
        for (u32 i = 0; i < 3U; i++) {
            if (extract_aop_loc0_cal(accel_node, accel_props[i], &audio_handoff.accel_cal[i]))
                audio_handoff.sensor_cal_mask |= (1U << i);
        }
    }
    int gyro_node = adt_path_offset(adt, "/arm-io/aop/iop-aop-nub/gyro");
    if (gyro_node >= 0) {
        for (u32 i = 0; i < 3U; i++) {
            if (extract_aop_loc0_cal(gyro_node, gyro_props[i], &audio_handoff.gyro_cal[i]))
                audio_handoff.sensor_cal_mask |= (1U << (3U + i));
        }
    }
    if (audio_handoff.sensor_cal_mask != 0U)
        audio_handoff.flags |= J804_AUDIO_FLAG_SENSOR_CAL_VALID;

    /* Sample read-only speaker-id strap GPIOs 166 (bit0) and 192 (bit1). */
    u32 g166 = 0, g192 = 0;
    if (safe_read32(J804_GPIO0_PAGE + 166 * 4, &g166) &&
        safe_read32(J804_GPIO0_PAGE + 192 * 4, &g192)) {
        audio_handoff.speaker_id = (g166 & 1U) | ((g192 & 1U) << 1);
    } else {
        audio_handoff.speaker_id = 0xFFFFFFFFU;
    }
}

int hv_audio_j804_prepare(void)
{
    if (chip_id != T8152 || board_id != J804_BOARD_ID || !hv_t8152_policy_armed())
        return 0;
    if (audio_prepared)
        return 0;

    void *arena = memalign(SZ_16K, HV_AUDIO_ARENA_SIZE);
    if (!arena) {
        printf("HV: T8152 Audio: cannot allocate 16 MiB DMA arena; skipping audio\n");
        return 0;
    }
    dc_civac_range(arena, HV_AUDIO_ARENA_SIZE);
    sysop("dsb sy");
    mmu_add_mapping((u64)arena, (u64)arena, HV_AUDIO_ARENA_SIZE, MAIR_IDX_NORMAL_NC, PERM_RW);
    memset(arena, 0, HV_AUDIO_ARENA_SIZE);
    sysop("dsb sy");

    if (audio_map_dart_sbr((u64)arena, HV_AUDIO_ARENA_SIZE) < 0) {
        printf("HV: T8152 Audio: dart-sbr setup failed; audio disabled this boot\n");
        return 0;
    }

    if (hv_t8152_allow(HV_AUDIO_ARENA_IPA, (u64)arena, HV_AUDIO_ARENA_SIZE, false,
                       "Borealis Audio DMA arena") < 0 ||
        hv_map_hw(HV_AUDIO_ARENA_IPA, (u64)arena, HV_AUDIO_ARENA_SIZE) < 0) {
        printf("HV: T8152 Audio: failed to map 16 MiB arena into stage 2\n");
        return -1;
    }

    static const struct {
        u64 base;
        u64 size;
        const char *name;
    } regions[] = {
        {J804_AOP_ASC_BASE, J804_AOP_ASC_SIZE, "Borealis AOP ASC (NTAS0081)"},
        {J804_AOP_MBOX_PAGE, J804_AOP_MBOX_PAGE_SIZE, "Borealis AOP mailbox (NTAS0081)"},
        {J804_AOP_SMBOX_PAGE, J804_AOP_SMBOX_PAGE_SIZE, "Borealis AOP setup mailbox (NTAS0081)"},
        {J804_ADMAC_LEAP_BASE, J804_ADMAC_LEAP_SIZE, "Borealis admac-leap-s (NTAS0081)"},
        {J804_ADMAC_BASE_NS_BASE, J804_ADMAC_BASE_NS_SIZE, "Borealis admac-base-ns (NTAS0081)"},
        {J804_I2C1_BASE, J804_I2C1_SIZE, "Borealis i2c1 CS42L84 (NTAS0081)"},
        {J804_I2C3_BASE, J804_I2C3_SIZE, "Borealis i2c3 SN012776 (NTAS0081)"},
    };

    for (unsigned int i = 0; i < ARRAY_SIZE(regions); i++) {
        if (hv_t8152_borealis_mmio_allow(regions[i].base, regions[i].size, regions[i].name) < 0)
            return -1;
    }

    if (hv_map_hook(J804_PMGR_G1_PAGE, audio_pmgr_g1_hook, J804_PMGR_G1_PAGE_SIZE) < 0) {
        printf("HV: T8152 Audio: PMGR G1 hook failed at 0x%lx\n", J804_PMGR_G1_PAGE);
        return -1;
    }

    memset(&audio_handoff, 0, sizeof(audio_handoff));
    audio_handoff.magic = J804_AUDIO_HANDOFF_MAGIC;
    audio_handoff.version = J804_AUDIO_HANDOFF_VERSION;
    audio_handoff.flags =
        J804_AUDIO_FLAG_MIC_READY | J804_AUDIO_FLAG_JACK_READY | J804_AUDIO_FLAG_SPKR_READY;
    audio_handoff.arena_ipa = HV_AUDIO_ARENA_IPA;
    audio_handoff.arena_pa = (u64)arena;
    audio_handoff.arena_size = HV_AUDIO_ARENA_SIZE;
    audio_handoff.dva_sid0_base = J804_AUDIO_DVA_SID0;
    audio_handoff.dva_sid1_base = J804_AUDIO_DVA_SID1;
    audio_handoff.amp_gain_max = 15U; /* +18.5 dBV */
    audio_handoff.dvc_floor = 40U;    /* -20.0 dB hard cap */
    audio_populate_adt_metadata();

    /* Back the RO handoff page with real RAM so Windows RtlCopyMemory (NEON ld1) works cleanly. */
    void *handoff_page = memalign(SZ_16K, HV_AUDIO_HANDOFF_SIZE);
    if (!handoff_page) {
        printf("HV: T8152 Audio: cannot allocate handoff page\n");
        return -1;
    }
    memset(handoff_page, 0, HV_AUDIO_HANDOFF_SIZE);
    memcpy(handoff_page, &audio_handoff, sizeof(audio_handoff));
    dc_civac_range(handoff_page, HV_AUDIO_HANDOFF_SIZE);
    sysop("dsb sy");
    if (hv_t8152_allow(HV_AUDIO_HANDOFF_BASE, (u64)handoff_page, HV_AUDIO_HANDOFF_SIZE, true,
                       "Borealis Audio handoff page") < 0 ||
        hv_map_hw_ro(HV_AUDIO_HANDOFF_BASE, (u64)handoff_page, HV_AUDIO_HANDOFF_SIZE) < 0) {
        printf("HV: T8152 Audio: handoff RO mapping failed at 0x%lx\n", HV_AUDIO_HANDOFF_BASE);
        return -1;
    }

    audio_prepared = true;
    {
        u32 aop_ctl = 0, aop_sts = 0, mb_ctl = 0, smb_ctl = 0;
        safe_read32(J804_AOP_ASC_BASE + 0x44, &aop_ctl);
        safe_read32(J804_AOP_ASC_BASE + 0x48, &aop_sts);
        safe_read32(J804_AOP_MBOX_PAGE + 0x80 + 0x20, &mb_ctl);
        safe_read32(J804_AOP_SMBOX_PAGE + 0x180 + 0x20, &smb_ctl);
        printf("HV: T8152 Audio: ready (handoff 0x%lx, arena IPA 0x%lx -> PA 0x%lx, "
               "flags 0x%x, spk_id %u, bop %s, aop_ctl=0x%x sts=0x%x mb=0x%x smb=0x%x)\n",
               HV_AUDIO_HANDOFF_BASE, HV_AUDIO_ARENA_IPA, (u64)arena, audio_handoff.flags,
               audio_handoff.speaker_id,
               (audio_handoff.flags & J804_AUDIO_FLAG_BOP_VALID) ? "valid" : "absent",
               aop_ctl, aop_sts, mb_ctl, smb_ctl);
    }
    return 0;
}
