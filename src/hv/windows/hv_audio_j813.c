/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * T8142 (J813/J815/J704) and T8152 (J804) AOP audio & sensors: the EL2 half of
 * AppleAopAudio's J804 ABI.
 *
 * Invariants:
 *   - On T8142: dart-aop (dart,t8110) is iBoot's and its stream configuration is
 *     never written. Only a vacant top-level slot of each stream's existing four-level
 *     root is pointed at one shared table pair mapping the 16 MiB arena; an occupied
 *     slot refuses that stream. The only DART register written is the T8110 per-stream
 *     TLB flush.
 *   - On T8152: dart-sbr (dart,gen3, shared with MTP SID 4) is never written at all:
 *     all 4 audio/AOP mappers (mapper-aop, mapper-exclave-aop, mapper-admac-base-ns,
 *     mapper-admac-leap-s) are validated atomically before any allocation or root
 *     write, mapped via vacant four-level Gen3 root slots, and flushed through
 *     /arm-io/dart-tlbi-aperture. Desktop T8152 (e.g. J873, which lacks
 *     /arm-io/admac-leap-s) fails closed with zero allocations and zero MMIO.
 *     Glass AppleAopT8152Hw.c requires ext_magic == 0 on T8152.
 *   - The AOP itself is not touched: Windows starts it (AppleAopAudio).
 *   - The handoff carries the ADT speaker metadata (bop-config, amp-tx-zd-config,
 *     speaker-config, and amp-dcblocker-config on T8142) and the AOP IMU calibration
 *     for the sensor broker. None of it is printed.
 *   - On any failure nothing is mapped for the guest and J8MEDCAP bit 0 stays clear,
 *     so the driver fails closed without touching the handoff IPA.
 */

#include "hv_audio_j813.h"
#include "adt.h"
#include "adt_gpio.h"
#include "cpu_regs.h"
#include "exception.h"
#include "hv.h"
#include "malloc.h"
#include "memory.h"
#include "soc.h"
#include "string.h"
#include "utils.h"

#define J714S_BOARD_ID 0x08
#define J704_BOARD_ID  0x22
#define J813_BOARD_ID  0x24
#define J815_BOARD_ID  0x26

#define T8110_PARAMS2             0x04UL
#define T8110_PARAMS2_CTC_FLUSH   BIT(4)
#define T8110_PARAMS3             0x08UL
#define T8110_PARAMS3_VER_MASK    0xfffU
#define T8110_TLB_CMD             0x80UL
#define T8110_TLB_CMD_BUSY        BIT(31)
#define T8110_TLB_CMD_V2_FLUSH    BIT(15)
#define T8110_TLB_FLUSH_SID       (1U << 8)
#define T8110_PROTECT             0x200UL
#define T8110_CTC_FLUSH           0x600UL
#define T8110_ENABLE_STREAMS(sid) (0xc00UL + 4UL * ((sid) >> 5))
#define T8110_TCR(sid)            (0x1000UL + 4UL * (sid))
#define T8110_TTBR(sid)        (0x1400UL + 4UL * (sid))
#define T8110_TCR_TRANSLATE    BIT(0)
#define T8110_TCR_FOUR_LEVEL   BIT(3)
#define T8110_TTBR_VALID       BIT(0)
#define T8110_TTBR_ADDR        GENMASK(29, 2)
#define T8110_TTBR_SHIFT       14
#define T8110_PTE_OFFSET       GENMASK(39, 10)
#define T8110_PTE_SP_END       GENMASK(51, 40)
#define T8110_PTE_VALID        BIT(0)
#define T8110_PAGE             SZ_16K
#define T8110_ROOT_ENTRIES     64U /* IOVA bits 41:36 */

#define GEN3_TCR_FOUR_LEVEL 9U
#define GEN3_ROUTE_OFF      0x4604UL
#define GEN3_ROUTE_MASK     0xFU
#define GEN3_TLBI_OP_SID    BIT(60)
#define GEN3_PTE_OFFSET     GENMASK(37, 10)
#define GEN3_GPIO_SPK_PIN0  166UL
#define GEN3_GPIO_SPK_PIN1  192UL

#define J813_DVA_SID0 0x11000000000ULL /* Linux t8142 aop/admac apple,dma-range */
#define J813_DVA_SID1 0x20000000000ULL /* setup port, ADT vm-base-1 */

/* Mirrors the ext_* fields AppleAopAudio appends to struct j804_audio_handoff. */
#define J813_AUDIO_EXT_MAGIC        0x5458334AU /* "J3XT" */
#define J813_AUDIO_FLAG_DCBLK_VALID (1U << 8)

struct j813_audio_handoff {
    struct j804_audio_handoff base;
    u32 ext_magic;
    u32 ext_board_id;
    u64 ext_dva_leap_base;
    u32 ext_amp_count;
    u8 ext_amp_dcblk[4];
    u32 ext_dart_mapped_mask;
    u32 ext_dart_protect;
    u32 ext_dart_tcr[4];
    u32 ext_dart_ttbr[4];
};

_Static_assert(sizeof(struct j804_audio_handoff) == 1008, "J804 handoff layout changed");
_Static_assert(__builtin_offsetof(struct j813_audio_handoff, ext_magic) == 1008,
               "J813 extension must follow the J804 layout");
_Static_assert(sizeof(struct j813_audio_handoff) <= HV_AUDIO_HANDOFF_SIZE, "handoff page");

/* The order of ext_dart_* and of the mapped mask bits. */
static const struct {
    u32 sid;
    u64 dva;
    const char *name;
} j813_streams[4] = {
    {0, J813_DVA_SID0, "aop"},
    {1, J813_DVA_SID1, "setup"},
    {8, J813_DVA_SID0, "admac-base-ns"},
    {11, J813_DVA_SID0, "admac-leap-s"},
};

static bool audio_j813_prepared;

bool hv_audio_j813_ready(void)
{
    return audio_j813_prepared;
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

static bool safe_write32(u64 pa, u32 val)
{
    enum exc_guard_t saved = exc_guard;
    int before = exc_count;
    exc_guard = GUARD_SKIP | GUARD_SILENT;
    write32(pa, val);
    sysop("dsb sy");
    sysop("isb");
    exc_guard = saved;
    return exc_count == before;
}

static inline u64 t8110_table_pte(u64 pa)
{
    return FIELD_PREP(T8110_PTE_OFFSET, pa >> T8110_TTBR_SHIFT) | T8110_PTE_VALID;
}

static inline u64 t8110_leaf_pte(u64 pa)
{
    return FIELD_PREP(T8110_PTE_OFFSET, pa >> T8110_TTBR_SHIFT) |
           FIELD_PREP(T8110_PTE_SP_END, 0xfff) | T8110_PTE_VALID;
}

static inline u64 gen3_table_pte(u64 pa)
{
    return FIELD_PREP(GEN3_PTE_OFFSET, pa >> T8110_TTBR_SHIFT) | T8110_PTE_VALID;
}

static inline u64 gen3_leaf_pte(u64 pa)
{
    return FIELD_PREP(GEN3_PTE_OFFSET, pa >> T8110_TTBR_SHIFT) |
           FIELD_PREP(T8110_PTE_SP_END, 0xfff) | T8110_PTE_VALID;
}

#ifdef HV_AUDIO_J813_HOST_TEST
extern u64 host_audio_root_read64(u64 root, u32 idx);
extern void host_audio_root_write64(u64 root, u32 idx, u64 val);
__attribute__((weak)) void host_audio_gen3_tlbi(u64 aperture, u64 lo, u64 hi)
{
    UNUSED(aperture);
    UNUSED(lo);
    UNUSED(hi);
}
#endif

static u64 audio_root_read64(u64 root, u32 idx)
{
#ifdef HV_AUDIO_J813_HOST_TEST
    return host_audio_root_read64(root, idx);
#else
    volatile u64 *entry = (volatile u64 *)(root + 8ULL * idx);
    dc_civac_range((void *)entry, 8);
    return *entry;
#endif
}

static void audio_root_write64(u64 root, u32 idx, u64 val)
{
#ifdef HV_AUDIO_J813_HOST_TEST
    host_audio_root_write64(root, idx, val);
#else
    volatile u64 *entry = (volatile u64 *)(root + 8ULL * idx);
    *entry = val;
    dc_cvac_range((void *)entry, 8);
    sysop("dsb sy");
#endif
}

static void audio_gen3_tlbi(u64 aperture, u64 route, u32 sid)
{
    u64 lo = GEN3_TLBI_OP_SID | ((route & GEN3_ROUTE_MASK) << 56) | ((u64)(sid & 0xffU) << 48);
    u64 hi = 0;

#ifdef HV_AUDIO_J813_HOST_TEST
    host_audio_gen3_tlbi(aperture, lo, hi);
#else
    dma_wmb();
    asm volatile("stp %0, %1, [%2]\n"
                 "dsb ish\n"
                 ".inst 0xd50881bf\n" /* tlbi vale1os, xzr */
                 "dsb osh\n"
                 :
                 : "r"(lo), "r"(hi), "r"(aperture)
                 : "memory");
#endif
}

static bool t8110_flush_sid(u64 dart_base, u32 sid)
{
    u32 p2 = 0, p3 = 0;

    if (safe_read32(dart_base + T8110_PARAMS2, &p2) && (p2 & T8110_PARAMS2_CTC_FLUSH)) {
        if (!safe_write32(dart_base + T8110_CTC_FLUSH, 1U))
            return false;
        int ctc_ok = 0;
        for (int i = 0; i < 10000; i++) {
            u32 cv = 0;
            if (!safe_read32(dart_base + T8110_CTC_FLUSH, &cv))
                return false;
            if (!(cv & 1U)) {
                ctc_ok = 1;
                break;
            }
            udelay(1);
        }
        if (!ctc_ok)
            return false;
    }

    u32 cmd = T8110_TLB_FLUSH_SID | sid;
    if (safe_read32(dart_base + T8110_PARAMS3, &p3) && (p3 & T8110_PARAMS3_VER_MASK) >= 0x202U)
        cmd |= T8110_TLB_CMD_V2_FLUSH;

    if (!safe_write32(dart_base + T8110_TLB_CMD, cmd))
        return false;
    for (int i = 0; i < 10000; i++) {
        u32 v = 0;
        if (!safe_read32(dart_base + T8110_TLB_CMD, &v))
            return false;
        if (!(v & T8110_TLB_CMD_BUSY))
            return true;
        udelay(1);
    }
    return false;
}

static bool audio_j813_find_dart_aop(u64 *base_out)
{
    if (!adt)
        return false;

    int trace[8];
    int dart = adt_path_offset_trace(adt, "/arm-io/dart-aop", trace);
    u64 base = 0, size = 0;

    if (dart < 0 || adt_path_offset(adt, "/arm-io/aop") < 0)
        return false;
    if (!adt_is_compatible(adt, dart, "dart,t8110"))
        return false;
    if (adt_get_reg(adt, trace, "reg", 0, &base, &size) < 0 || !base || size < 0x2000UL)
        return false;

    *base_out = base;
    return true;
}

/*
 * Point a vacant root slot of each stream at one L1 (entry 0 -> one L2 of 1024 leaf PTEs).
 * Returns the mask of streams that now translate the arena.
 */
static u32 audio_j813_map_dart(u64 dart_base, u32 protect, u64 arena_pa, u64 dram_lo, u64 dram_hi,
                               struct j813_audio_handoff *h)
{
    u64 *l1 = memalign(T8110_PAGE, T8110_PAGE);
    u64 *l2 = memalign(T8110_PAGE, T8110_PAGE);
    u32 mapped = 0;

    if (!l1 || !l2) {
        free(l1);
        free(l2);
        printf("HV: J813 Audio: cannot allocate dart-aop tables\n");
        return 0;
    }
    memset(l1, 0, T8110_PAGE);
    memset(l2, 0, T8110_PAGE);
    for (u32 i = 0; i < HV_AUDIO_ARENA_SIZE / T8110_PAGE; i++)
        l2[i] = t8110_leaf_pte(arena_pa + (u64)i * T8110_PAGE);
    l1[0] = t8110_table_pte((u64)l2);
    dc_cvac_range(l2, T8110_PAGE);
    dc_cvac_range(l1, T8110_PAGE);
    sysop("dsb sy");

    h->ext_dart_protect = protect;

    u64 l1_pte = t8110_table_pte((u64)l1);
    for (u32 n = 0; n < ARRAY_SIZE(j813_streams); n++) {
        u32 sid = j813_streams[n].sid;
        u32 tcr = 0, ttbr = 0;

        if (!safe_read32(dart_base + T8110_TCR(sid), &tcr) ||
            !safe_read32(dart_base + T8110_TTBR(sid), &ttbr)) {
            printf("HV: J813 Audio: dart-aop SID %u read faulted\n", sid);
            continue;
        }
        h->ext_dart_tcr[n] = tcr;
        h->ext_dart_ttbr[n] = ttbr;
        if (!(ttbr & T8110_TTBR_VALID) || !(tcr & T8110_TCR_TRANSLATE) ||
            !(tcr & T8110_TCR_FOUR_LEVEL)) {
            printf("HV: J813 Audio: dart-aop SID %u (%s) has no four-level root "
                   "(TCR=0x%x TTBR=0x%x); stream skipped\n",
                   sid, j813_streams[n].name, tcr, ttbr);
            continue;
        }

        u64 root = (u64)FIELD_GET(T8110_TTBR_ADDR, ttbr) << T8110_TTBR_SHIFT;
        u32 idx = (u32)(j813_streams[n].dva >> 36);
        if (root < dram_lo || root + T8110_PAGE > dram_hi || idx >= T8110_ROOT_ENTRIES) {
            printf("HV: J813 Audio: dart-aop SID %u root 0x%lx outside DRAM; skipped\n", sid, root);
            continue;
        }

        u64 cur = audio_root_read64(root, idx);
        if (cur & T8110_PTE_VALID) {
            if (cur != l1_pte) {
                printf("HV: J813 Audio: dart-aop SID %u slot %u in use (0x%lx); skipped\n", sid,
                       idx, cur);
                continue;
            }
        } else {
            audio_root_write64(root, idx, l1_pte);
        }
        if (!t8110_flush_sid(dart_base, sid)) {
            printf("HV: J813 Audio: dart-aop SID %u TLB flush did not complete\n", sid);
            continue;
        }
        mapped |= BIT(n);
    }

    h->ext_dart_mapped_mask = mapped;
    printf("HV: J813 Audio: dart-aop protect=0x%x streams mapped 0x%x "
           "(aop/setup/base-ns/leap-s)\n",
           protect, mapped);
    return mapped;
}

static u32 le32_at(const u8 *p)
{
    return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24);
}

static bool extract_loc0_cal(int node, const char *prop_name, struct j804_aop_cal_slot *out)
{
    u32 len = 0;
    const u8 *prop = adt_getprop(adt, node, prop_name, &len);
    if (!prop || len < 4 || prop[3] != 1U)
        return false;

    u32 count = prop[2];
    u32 at = 4U;
    for (u32 i = 0; i < count; i++) {
        if (at + 8U > len)
            return false;
        u32 loc = le32_at(prop + at);
        u32 plen = le32_at(prop + at + 4U);
        if (plen > len - (at + 8U))
            return false;
        if (loc == 0U) {
            if (plen == 0U || plen > J804_AOP_CAL_MAX_BYTES)
                return false;
            memcpy(out->data, prop + at + 8U, plen);
            out->len = plen;
            return true;
        }
        at += 8U + plen;
    }
    return false;
}

static u32 audio_t8142_amp_count(void)
{
    static const char *const buses[2] = {"/arm-io/i2c1", "/arm-io/i2c3"};
    u32 count = 0;

    for (u32 b = 0; b < ARRAY_SIZE(buses); b++) {
        int bus = adt_path_offset(adt, buses[b]);
        if (bus >= 0) {
            int child = bus;
            ADT_FOREACH_CHILD(adt, child)
            {
                if (adt_is_compatible(adt, child, "audio-control,sn012776"))
                    count++;
            }
        }
    }
    if (count == 4U || count == 6U)
        return count;
    return (chip_id == T8142 && board_id == J813_BOARD_ID) ? 4U : 6U;
}

static void audio_j813_adt_metadata(struct j813_audio_handoff *h, u32 amp_count,
                                    bool write_j813_ext)
{
    struct j804_audio_handoff *b = &h->base;
    int spk = adt_path_offset(adt, "/arm-io/i2c3/audio-speaker");
    if (spk < 0)
        spk = adt_path_offset(adt, "/arm-io/i2c1/audio-speaker");

    if (spk >= 0) {
        u32 len = 0;
        const u8 *v = adt_getprop(adt, spk, "bop-config", &len);
        if (v && len == sizeof(b->bop_config)) {
            memcpy(b->bop_config, v, len);
            b->flags |= J804_AUDIO_FLAG_BOP_VALID;
        }
        /* One 8-byte row per amp in speaker-config order: 4 on J813, 6 on J815/J704/J804. */
        v = adt_getprop(adt, spk, "amp-tx-zd-config", &len);
        if (v && len == amp_count * sizeof(b->amp_tx_zd[0]) && len <= sizeof(b->amp_tx_zd))
            memcpy(b->amp_tx_zd, v, len);
        v = adt_getprop(adt, spk, "speaker-config", &len);
        if (v && len > 0 && len <= sizeof(b->speaker_config)) {
            memcpy(b->speaker_config, v, len);
            b->speaker_config_len = len;
        }
        if (write_j813_ext) {
            v = adt_getprop(adt, spk, "amp-dcblocker-config", &len);
            if (v && len >= 2) {
                h->ext_amp_dcblk[0] = v[0];
                h->ext_amp_dcblk[1] = v[1];
                b->flags |= J813_AUDIO_FLAG_DCBLK_VALID;
            }
        }
        u32 find_spid = 0;
        if (write_j813_ext &&
            ADT_GETPROP(adt, spk, "find-speaker-id", &find_spid) == sizeof(find_spid) &&
            find_spid == 1U) {
            static const char *const strap_props[2] = {"function-speaker-id0",
                                                       "function-speaker-id1"};
            u32 id = 0, resolved = 0;
            for (u32 i = 0; i < 2U; i++) {
                struct adt_gpio_pin pin;
                u32 cfg = 0, val = 0;
                if (adt_gpio_function_pin(adt, spk, strap_props[i], &pin) == 0 &&
                    safe_read32(pin.reg, &cfg)) {
                    u32 in = (cfg & ~(ADT_GPIO_PIN_MODE | ADT_GPIO_PIN_PERIPH)) |
                             FIELD_PREP(ADT_GPIO_PIN_MODE, ADT_GPIO_PIN_MODE_IN) |
                             ADT_GPIO_PIN_INPUT_EN;
                    if (in != cfg && !safe_write32(pin.reg, in))
                        continue;
                    if (!safe_read32(pin.reg, &val))
                        continue;
                    u32 level = !!(val & ADT_GPIO_PIN_DATA) ^ !pin.active_high;
                    id |= level << i;
                    resolved++;
                }
            }
            if (resolved > 0U) {
                u32 vlen = 0;
                const u8 *vids = adt_getprop(adt, spk, "valid-speaker-ids", &vlen);
                bool listed = false;
                if (vids) {
                    for (u32 off = 0; off + 4U <= vlen; off += 4U) {
                        if (le32_at(vids + off) == id)
                            listed = true;
                    }
                }
                b->speaker_id = listed ? id : 0xFFFFU;
                printf("HV: T8142/T6050 Audio: sampled speaker_id=%u (listed=%u)\n", b->speaker_id,
                       listed ? 1U : 0U);
            }
        }
    }

    static const char *const accel_props[3] = {"accel-range-intr-cal", "accel-nominal-extr-cal",
                                               "accel-range-extr-cal"};
    static const char *const gyro_props[3] = {"gyro-range-intr-cal", "gyro-nominal-extr-cal",
                                              "gyro-range-extr-cal"};
    int accel = adt_path_offset(adt, "/arm-io/aop/iop-aop-nub/accel");
    int gyro = adt_path_offset(adt, "/arm-io/aop/iop-aop-nub/gyro");
    for (u32 i = 0; i < 3U; i++) {
        if (accel >= 0 && extract_loc0_cal(accel, accel_props[i], &b->accel_cal[i]))
            b->sensor_cal_mask |= BIT(i);
        if (gyro >= 0 && extract_loc0_cal(gyro, gyro_props[i], &b->gyro_cal[i]))
            b->sensor_cal_mask |= BIT(3 + i);
    }
    if (b->sensor_cal_mask)
        b->flags |= J804_AUDIO_FLAG_SENSOR_CAL_VALID;
}

struct audio_t8152_hw {
    u64 dart_base;
    u64 tlbi_aperture;
    u32 sids[4];
};

static const struct {
    const char *mapper_path;
    u64 dva;
    const char *name;
} t8152_audio_streams[4] = {
    {"/arm-io/dart-sbr/mapper-aop", J813_DVA_SID0, "aop"},
    {"/arm-io/dart-sbr/mapper-exclave-aop", J813_DVA_SID1, "exclave-aop"},
    {"/arm-io/dart-sbr/mapper-admac-base-ns", J813_DVA_SID0, "admac-base-ns"},
    {"/arm-io/dart-sbr/mapper-admac-leap-s", J813_DVA_SID0, "admac-leap-s"},
};

static bool audio_t8152_find_dart_sbr(struct audio_t8152_hw *hw)
{
    if (!adt)
        return false;

    int aop = adt_path_offset(adt, "/arm-io/aop");
    if (aop < 0 || !adt_is_compatible(adt, aop, "iop,ascwrap-v8"))
        return false;
    /* Desktop T8152 (e.g. J873) lacks admac-leap-s: fail closed with 0 allocs and 0 MMIO. */
    if (adt_path_offset(adt, "/arm-io/aop-exclave-mailbox") < 0 ||
        adt_path_offset(adt, "/arm-io/admac-base-ns") < 0 ||
        adt_path_offset(adt, "/arm-io/admac-leap-s") < 0)
        return false;

    int dart_trace[8];
    int dart = adt_path_offset_trace(adt, "/arm-io/dart-sbr", dart_trace);
    u64 dart_base = 0, dart_size = 0;
    if (dart < 0 || !adt_is_compatible(adt, dart, "dart,gen3"))
        return false;
    if (adt_get_reg(adt, dart_trace, "reg", 0, &dart_base, &dart_size) < 0 || !dart_base ||
        dart_size < GEN3_ROUTE_OFF + 4UL)
        return false;

    u32 sid_count = 0;
    if (ADT_GETPROP(adt, dart, "sid-count", &sid_count) != sizeof(sid_count) || !sid_count ||
        sid_count > 256U)
        return false;

    int tlbi_trace[8];
    int tlbi_node = adt_path_offset_trace(adt, "/arm-io/dart-tlbi-aperture", tlbi_trace);
    u64 ap_base = 0, ap_size = 0;
    if (tlbi_node < 0 || adt_get_reg(adt, tlbi_trace, "reg", 0, &ap_base, &ap_size) < 0 ||
        !ap_base || ap_size < 16)
        return false;

    u32 off_len = 0;
    const void *off_prop = adt_getprop(adt, dart, "tlbi-aperture-offset", &off_len);
    u64 ap_off = 0;
    if (off_prop && off_len == sizeof(u64)) {
        memcpy(&ap_off, off_prop, sizeof(u64));
    } else if (off_prop && off_len == sizeof(u32)) {
        u32 tmp = 0;
        memcpy(&tmp, off_prop, sizeof(u32));
        ap_off = tmp;
    } else {
        return false;
    }
    if ((ap_off & 15ULL) || ap_off > ap_size - 16ULL)
        return false;

    for (u32 n = 0; n < ARRAY_SIZE(t8152_audio_streams); n++) {
        int mnode = adt_path_offset(adt, t8152_audio_streams[n].mapper_path);
        u32 rlen = 0;
        const u8 *rprop = mnode >= 0 ? adt_getprop(adt, mnode, "reg", &rlen) : NULL;
        if (!rprop || rlen < sizeof(u32))
            return false;
        u32 sid = le32_at(rprop);
        if (sid >= sid_count)
            return false;
        hw->sids[n] = sid;
    }

    hw->dart_base = dart_base;
    hw->tlbi_aperture = ap_base + ap_off;
    return true;
}

static u32 audio_t8152_read_speaker_id(void)
{
    int trace[8];
    int gpio = adt_path_offset_trace(adt, "/arm-io/gpio0", trace);
    u64 base = 0, size = 0;
    if (gpio < 0 || adt_get_reg(adt, trace, "reg", 0, &base, &size) < 0 || !base ||
        size < (GEN3_GPIO_SPK_PIN1 + 1UL) * 4UL)
        return 0xFFFFFFFFU;

    u32 g0 = 0, g1 = 0;
    if (!safe_read32(base + GEN3_GPIO_SPK_PIN0 * 4UL, &g0) ||
        !safe_read32(base + GEN3_GPIO_SPK_PIN1 * 4UL, &g1))
        return 0xFFFFFFFFU;
    return (g0 & 1U) | ((g1 & 1U) << 1);
}

static int audio_t8152_prepare(void)
{
    struct audio_t8152_hw hw;
    if (!audio_t8152_find_dart_sbr(&hw))
        return 0;

    int chosen = adt_path_offset(adt, "/chosen");
    u64 dram_base = 0, dram_size = 0;
    if (chosen < 0 || ADT_GETPROP(adt, chosen, "dram-base", &dram_base) != sizeof(dram_base) ||
        ADT_GETPROP(adt, chosen, "dram-size", &dram_size) != sizeof(dram_size) ||
        dram_size < T8110_PAGE || dram_base > UINT64_MAX - dram_size) {
        printf("HV: T8152 Audio: no DRAM bounds in /chosen; audio disabled\n");
        return 0;
    }
    u64 dram_end = dram_base + dram_size;

    u32 route_raw = 0;
    if (!safe_read32(hw.dart_base + GEN3_ROUTE_OFF, &route_raw)) {
        printf("HV: T8152 Audio: dart-sbr route read faulted; audio disabled\n");
        return 0;
    }
    u64 route = route_raw & GEN3_ROUTE_MASK;

    /*
     * Validate ALL 4 dart-sbr streams atomically before allocating the arena/tables
     * or mutating any root table entry (dart-sbr is shared with EL2 MTP SID 4).
     */
    u64 roots[4];
    u32 idxs[4];
    for (u32 n = 0; n < ARRAY_SIZE(t8152_audio_streams); n++) {
        u32 sid = hw.sids[n];
        u32 enabled = 0, tcr = 0, ttbr = 0;
        if (!safe_read32(hw.dart_base + T8110_ENABLE_STREAMS(sid), &enabled) ||
            !safe_read32(hw.dart_base + T8110_TCR(sid), &tcr) ||
            !safe_read32(hw.dart_base + T8110_TTBR(sid), &ttbr)) {
            printf("HV: T8152 Audio: dart-sbr SID %u read faulted; audio disabled\n", sid);
            return 0;
        }
        if (!(enabled & BIT(sid & 31U)) || tcr != GEN3_TCR_FOUR_LEVEL ||
            !(ttbr & T8110_TTBR_VALID) || (ttbr & ~(T8110_TTBR_ADDR | T8110_TTBR_VALID))) {
            printf("HV: T8152 Audio: dart-sbr SID %u (%s) not active 4-level translating "
                   "(EN=0x%x TCR=0x%x TTBR=0x%x); audio disabled\n",
                   sid, t8152_audio_streams[n].name, enabled, tcr, ttbr);
            return 0;
        }
        u64 root = (u64)FIELD_GET(T8110_TTBR_ADDR, ttbr) << T8110_TTBR_SHIFT;
        u32 idx = (u32)(t8152_audio_streams[n].dva >> 36);
        if (root < dram_base || root > dram_end - T8110_PAGE || idx >= T8110_ROOT_ENTRIES) {
            printf("HV: T8152 Audio: dart-sbr SID %u root 0x%lx outside DRAM; audio disabled\n",
                   sid, root);
            return 0;
        }
        u64 cur = audio_root_read64(root, idx);
        if (cur & T8110_PTE_VALID) {
            printf("HV: T8152 Audio: dart-sbr SID %u slot %u already occupied (0x%lx); "
                   "audio disabled\n",
                   sid, idx, cur);
            return 0;
        }
        roots[n] = root;
        idxs[n] = idx;
    }

    struct j813_audio_handoff *h = memalign(SZ_16K, HV_AUDIO_HANDOFF_SIZE);
    void *arena = memalign(SZ_16K, HV_AUDIO_ARENA_SIZE);
    u64 *l1 = memalign(T8110_PAGE, T8110_PAGE);
    u64 *l2 = memalign(T8110_PAGE, T8110_PAGE);
    if (!h || !arena || !l1 || !l2) {
        free(h);
        free(arena);
        free(l1);
        free(l2);
        printf("HV: T8152 Audio: cannot allocate arena/tables/handoff; audio disabled\n");
        return 0;
    }

    memset(h, 0, HV_AUDIO_HANDOFF_SIZE);
    dc_civac_range(arena, HV_AUDIO_ARENA_SIZE);
    sysop("dsb sy");
    mmu_add_mapping((u64)arena, (u64)arena, HV_AUDIO_ARENA_SIZE, MAIR_IDX_NORMAL_NC, PERM_RW);
    memset(arena, 0, HV_AUDIO_ARENA_SIZE);
    sysop("dsb sy");

    memset(l1, 0, T8110_PAGE);
    memset(l2, 0, T8110_PAGE);
    for (u32 i = 0; i < HV_AUDIO_ARENA_SIZE / T8110_PAGE; i++)
        l2[i] = gen3_leaf_pte((u64)arena + (u64)i * T8110_PAGE);
    l1[0] = gen3_table_pte((u64)l2);
    dc_cvac_range(l2, T8110_PAGE);
    dc_cvac_range(l1, T8110_PAGE);
    sysop("dsb sy");

    u64 l1_pte = gen3_table_pte((u64)l1);
    for (u32 n = 0; n < ARRAY_SIZE(t8152_audio_streams); n++) {
        audio_root_write64(roots[n], idxs[n], l1_pte);
        audio_gen3_tlbi(hw.tlbi_aperture, route, hw.sids[n]);
    }

    /* Glass AppleAopT8152Hw.c requires the J813 extension tail (ext_magic) to stay 0. */
    struct j804_audio_handoff *b = &h->base;
    b->magic = J804_AUDIO_HANDOFF_MAGIC;
    b->version = J804_AUDIO_HANDOFF_VERSION;
    b->flags = J804_AUDIO_FLAG_MIC_READY | J804_AUDIO_FLAG_JACK_READY | J804_AUDIO_FLAG_SPKR_READY;
    b->speaker_id = audio_t8152_read_speaker_id();
    b->arena_ipa = HV_AUDIO_ARENA_IPA;
    b->arena_pa = (u64)arena;
    b->arena_size = HV_AUDIO_ARENA_SIZE;
    b->dva_sid0_base = J813_DVA_SID0;
    b->dva_sid1_base = J813_DVA_SID1;
    b->amp_gain_max = 15U;
    b->dvc_floor = 40U;
    audio_j813_adt_metadata(h, 6U, false);

    dc_civac_range(h, HV_AUDIO_HANDOFF_SIZE);
    sysop("dsb sy");
    if (hv_map_hw(HV_AUDIO_ARENA_IPA, (u64)arena, HV_AUDIO_ARENA_SIZE) < 0 ||
        hv_map_hw_ro(HV_AUDIO_HANDOFF_BASE, (u64)h, HV_AUDIO_HANDOFF_SIZE) < 0) {
        printf("HV: T8152 Audio: stage-2 mapping failed; audio disabled\n");
        return -1;
    }

    audio_j813_prepared = true;
    printf("HV: T8152 Audio: ready (board 0x%x, dart-sbr SIDs %u/%u/%u/%u, speaker_id 0x%x, "
           "handoff 0x%lx, arena IPA 0x%lx -> PA 0x%lx, flags 0x%x)\n",
           board_id, hw.sids[0], hw.sids[1], hw.sids[2], hw.sids[3], b->speaker_id,
           HV_AUDIO_HANDOFF_BASE, HV_AUDIO_ARENA_IPA, (u64)arena, b->flags);
    return 0;
}

int hv_audio_j813_prepare(void)
{
    if (audio_j813_prepared || !adt)
        return 0;
    if (chip_id == T8152)
        return audio_t8152_prepare();
    bool supported =
        (chip_id == T8142 &&
         (board_id == J813_BOARD_ID || board_id == J815_BOARD_ID || board_id == J704_BOARD_ID)) ||
        (chip_id == T6050 && board_id == J714S_BOARD_ID);
    if (!supported)
        return 0;

    u64 dart_base = 0;
    if (!audio_j813_find_dart_aop(&dart_base))
        return 0;

    int chosen = adt_path_offset(adt, "/chosen");
    u64 dram_base = 0, dram_size = 0;
    if (chosen < 0 || ADT_GETPROP(adt, chosen, "dram-base", &dram_base) != sizeof(dram_base) ||
        ADT_GETPROP(adt, chosen, "dram-size", &dram_size) != sizeof(dram_size) ||
        dram_size < T8110_PAGE || dram_base > UINT64_MAX - dram_size) {
        printf("HV: J813 Audio: no DRAM bounds in /chosen; audio disabled\n");
        return 0;
    }

    u32 protect = 0;
    if (!safe_read32(dart_base + T8110_PROTECT, &protect)) {
        printf("HV: J813 Audio: dart-aop register read faulted; audio disabled\n");
        return 0;
    }

    struct j813_audio_handoff *h = memalign(SZ_16K, HV_AUDIO_HANDOFF_SIZE);
    void *arena = memalign(SZ_16K, HV_AUDIO_ARENA_SIZE);
    if (!h || !arena) {
        free(h);
        free(arena);
        printf("HV: J813 Audio: cannot allocate the arena/handoff; audio disabled\n");
        return 0;
    }
    memset(h, 0, HV_AUDIO_HANDOFF_SIZE);
    dc_civac_range(arena, HV_AUDIO_ARENA_SIZE);
    sysop("dsb sy");
    mmu_add_mapping((u64)arena, (u64)arena, HV_AUDIO_ARENA_SIZE, MAIR_IDX_NORMAL_NC, PERM_RW);
    mmu_flush_own_tlb();
    memset(arena, 0, HV_AUDIO_ARENA_SIZE);
    dc_civac_range(arena, HV_AUDIO_ARENA_SIZE);
    sysop("dsb sy");

    u32 mapped =
        audio_j813_map_dart(dart_base, protect, (u64)arena, dram_base, dram_base + dram_size, h);
    if ((mapped & (BIT(0) | BIT(1))) != (BIT(0) | BIT(1))) {
        printf("HV: J813 Audio: AOP or setup-port stream not mapped (0x%x); audio disabled\n",
               mapped);
        return 0;
    }

    struct j804_audio_handoff *b = &h->base;
    b->magic = J804_AUDIO_HANDOFF_MAGIC;
    b->version = J804_AUDIO_HANDOFF_VERSION;
    if (mapped & BIT(3))
        b->flags |= J804_AUDIO_FLAG_MIC_READY;
    if (mapped & BIT(2))
        b->flags |= J804_AUDIO_FLAG_JACK_READY | J804_AUDIO_FLAG_SPKR_READY;
    b->speaker_id = 0xFFFFFFFFU; /* J813 has no speaker-id straps */
    b->arena_ipa = HV_AUDIO_ARENA_IPA;
    b->arena_pa = (u64)arena;
    b->arena_size = HV_AUDIO_ARENA_SIZE;
    b->dva_sid0_base = J813_DVA_SID0;
    b->dva_sid1_base = J813_DVA_SID1;
    b->amp_gain_max = 15U;
    b->dvc_floor = 40U;
    u32 amp_count = audio_t8142_amp_count();
    audio_j813_adt_metadata(h, amp_count, true);

    h->ext_magic = J813_AUDIO_EXT_MAGIC;
    h->ext_board_id = board_id;
    h->ext_dva_leap_base = J813_DVA_SID0;
    h->ext_amp_count = amp_count;

    dc_civac_range(h, HV_AUDIO_HANDOFF_SIZE);
    sysop("dsb sy");
    if (hv_map_hw(HV_AUDIO_ARENA_IPA, (u64)arena, HV_AUDIO_ARENA_SIZE) < 0 ||
        hv_map_hw_ro(HV_AUDIO_HANDOFF_BASE, (u64)h, HV_AUDIO_HANDOFF_SIZE) < 0) {
        printf("HV: T8142 Audio: stage-2 mapping failed; audio disabled\n");
        return -1;
    }

    audio_j813_prepared = true;
    printf("HV: T8142 Audio: ready (board 0x%x, amps %u, handoff 0x%lx, arena IPA 0x%lx -> PA "
           "0x%lx, flags 0x%x, bop %s, dcblk %s)\n",
           board_id, amp_count, HV_AUDIO_HANDOFF_BASE, HV_AUDIO_ARENA_IPA, (u64)arena, b->flags,
           (b->flags & J804_AUDIO_FLAG_BOP_VALID) ? "valid" : "absent",
           (b->flags & J813_AUDIO_FLAG_DCBLK_VALID) ? "valid" : "absent");
    return 0;
}

#ifdef HV_AUDIO_J813_HOST_TEST
void hv_audio_j813_host_reset(void)
{
    audio_j813_prepared = false;
}
#endif
