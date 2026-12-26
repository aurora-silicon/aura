/* SPDX-License-Identifier: MIT */

#include "hv_dart_gen3_tlbi.h"
#include "adt.h"
#include "exception.h"
#include "string.h"
#include "utils.h"

#define DART_GEN3_ROUTE       0x4604UL
#define DART_GEN3_ROUTE_MASK  0xFU
#define DART_GEN3_TLBI_OP_SID BIT(60)
#define DART_GEN3_TLBI_OP_RNG (BIT(61) | BIT(60))
#define DART_GEN3_MAX_BANKS   8U

static DECLARE_SPINLOCK(gen3_tlbi_lock);

static inline void gen3_tlbi_broadcast(u64 aperture, u64 lo, u64 hi)
{
#ifdef HV_DART_GEN3_TLBI_HOST_TEST
    hv_dart_gen3_host_tlbi_stp(aperture, lo, hi);
#else
    asm volatile("stp %0, %1, [%2]\n"
                 "dsb ish\n"
                 ".inst 0xd50881bf\n" /* tlbi vale1os, xzr */
                 "dsb osh\n"
                 :
                 : "r"(lo), "r"(hi), "r"(aperture)
                 : "memory");
#endif
}

struct gen3_dart_target {
    u64 aperture;
    u64 banks[DART_GEN3_MAX_BANKS];
    u32 nbanks;
    bool valid;
};

enum gen3_dart_slot {
    GEN3_SLOT_DCP = 0,
    GEN3_SLOT_DISP0,
    GEN3_SLOT_ISP,
    GEN3_SLOT_ANE,
    GEN3_SLOT_AVD,
    GEN3_SLOT_AVE,
    GEN3_SLOT_COUNT,
};

static struct gen3_dart_target gen3_targets[GEN3_SLOT_COUNT];

static bool gen3_resolve_node(const char *path, struct gen3_dart_target *out)
{
    int trace[8];
    int node = adt_path_offset_trace(adt, path, trace);
    if (node < 0 || !adt_is_compatible(adt, node, "dart,gen3"))
        return false;

    int tlbi_trace[8];
    int tlbi_node = adt_path_offset_trace(adt, "/arm-io/dart-tlbi-aperture", tlbi_trace);
    if (tlbi_node < 0)
        return false;

    u64 ap_base = 0, ap_size = 0;
    if (adt_get_reg(adt, tlbi_trace, "reg", 0, &ap_base, &ap_size) < 0 || !ap_base || ap_size < 16)
        return false;

    u32 off_len = 0;
    const void *off_prop = adt_getprop(adt, node, "tlbi-aperture-offset", &off_len);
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

    u32 inst_len = 0;
    const u8 *inst = adt_getprop(adt, node, "instance", &inst_len);
    u32 inst_cnt = (inst && (inst_len % 16U) == 0) ? (inst_len / 16U) : 0U;

    out->aperture = ap_base + ap_off;
    out->nbanks = 0;
    for (int idx = 0; idx < 16 && out->nbanks < DART_GEN3_MAX_BANKS; idx++) {
        u64 base = 0, size = 0;
        if (adt_get_reg(adt, trace, "reg", idx, &base, &size) < 0)
            break;
        if (!base || size < DART_GEN3_ROUTE + 4UL)
            continue;
        if (inst_cnt && (u32)idx < inst_cnt) {
            if (memcmp(inst + (u32)idx * 16U, "TRAD", 4) != 0)
                continue;
        }
        out->banks[out->nbanks++] = base;
    }
    out->valid = out->nbanks > 0;
    return out->valid;
}

/*
 * Resolve all Gen3 DART targets once on the boot CPU before guest entry (and
 * before adt_proxy_guest_begin() reserves the ADT for the boot CPU). Runtime
 * HVC handlers only read this static table so calls from any secondary CPU
 * succeed without touching the ADT.
 */
void hv_dart_gen3_tlbi_init(void)
{
    memset(gen3_targets, 0, sizeof(gen3_targets));
    gen3_resolve_node("/arm-io/dart-dcp", &gen3_targets[GEN3_SLOT_DCP]);
    gen3_resolve_node("/arm-io/dart-disp0", &gen3_targets[GEN3_SLOT_DISP0]);
    if (!gen3_resolve_node("/arm-io/dart-isp", &gen3_targets[GEN3_SLOT_ISP]))
        gen3_resolve_node("/arm-io/dart-isp0", &gen3_targets[GEN3_SLOT_ISP]);
    if (!gen3_resolve_node("/arm-io/dart-ane", &gen3_targets[GEN3_SLOT_ANE]))
        gen3_resolve_node("/arm-io/dart-ane0", &gen3_targets[GEN3_SLOT_ANE]);
    gen3_resolve_node("/arm-io/dart-avd", &gen3_targets[GEN3_SLOT_AVD]);
    gen3_resolve_node("/arm-io/dart-ave", &gen3_targets[GEN3_SLOT_AVE]);
}

static s64 gen3_flush_banks(const struct gen3_dart_target *t, bool range, u64 sid, u64 first_page,
                            u64 last_page)
{
    s64 status = 0;
    spin_lock(&gen3_tlbi_lock);
#ifndef HV_DART_GEN3_TLBI_HOST_TEST
    dma_wmb();
#endif
    enum exc_guard_t saved = exc_guard;
    int before = exc_count;
    exc_guard = GUARD_MARK | GUARD_SILENT;

    for (u32 i = 0; i < t->nbanks; i++) {
        u32 rval = read32(t->banks[i] + DART_GEN3_ROUTE);
        sysop("dsb sy");
        if (exc_count != before) {
            status = -3;
            break;
        }
        u64 route = (u64)(rval & DART_GEN3_ROUTE_MASK);
        u64 lo, hi;
        if (range) {
            lo = DART_GEN3_TLBI_OP_RNG | (route << 56) | (first_page << 14);
            hi = last_page << 14;
        } else {
            lo = DART_GEN3_TLBI_OP_SID | (route << 56) | ((sid & 0xFFULL) << 48);
            hi = 0;
        }
        gen3_tlbi_broadcast(t->aperture, lo, hi);
    }

    exc_guard = saved;
    spin_unlock(&gen3_tlbi_lock);
    return status;
}

static s64 gen3_flush_sid_range(const struct gen3_dart_target *t, u64 sid, u64 sid_count)
{
    if (sid == 0xFFFFULL) {
        for (u64 s = 0; s < sid_count; s++) {
            s64 rc = gen3_flush_banks(t, false, s, 0, 0);
            if (rc < 0)
                return rc;
        }
        return 0;
    }
    return gen3_flush_banks(t, false, sid, 0, 0);
}

bool hv_dart_gen3_tlbi_hvc(u64 regs[4])
{
    s64 status = -1;
    u64 ack = 0;

    switch (regs[0]) {
        case HV_WINDOWS_J804_DISP_TLBI_CALL: {
            ack = HV_WINDOWS_J804_DISP_TLBI_ACK;
            const struct gen3_dart_target *target = NULL;
            u64 expected_sid = 0;
            if (regs[1] == 0) {
                target = &gen3_targets[GEN3_SLOT_DCP];
                expected_sid = 23;
            } else if (regs[1] == 1) {
                target = &gen3_targets[GEN3_SLOT_DISP0];
                expected_sid = 16;
            } else if (regs[1] == 2) {
                target = &gen3_targets[GEN3_SLOT_DISP0];
                expected_sid = 0;
            }
            if (!target || regs[2] != expected_sid) {
                status = -2;
            } else if (target->valid) {
                status = gen3_flush_banks(target, false, regs[2], 0, 0);
            }
            break;
        }
        case HV_WINDOWS_ISP_TLBI_CALL: {
            ack = HV_WINDOWS_ISP_TLBI_ACK;
            const struct gen3_dart_target *target = &gen3_targets[GEN3_SLOT_ISP];
            if (regs[1] > 1ULL) {
                status = -2;
            } else if (target->valid) {
                if (regs[1] == 0ULL) {
                    status = gen3_flush_banks(target, false, 0, 0, 0);
                } else {
                    u64 first_page = (regs[2] & 0xFFFFFFFFFULL) >> 14;
                    u64 last_page = (regs[3] & 0xFFFFFFFFFULL) >> 14;
                    status = gen3_flush_banks(target, true, 0, first_page, last_page);
                }
            }
            break;
        }
        case HV_WINDOWS_ANE_TLBI_CALL: {
            ack = HV_WINDOWS_ANE_TLBI_ACK;
            const struct gen3_dart_target *target = &gen3_targets[GEN3_SLOT_ANE];
            /* SID 0 ONLY across all ANE Gen3 DART banks (never touch Exclave SIDs 1..7). */
            if (target->valid)
                status = gen3_flush_banks(target, false, 0, 0, 0);
            break;
        }
        case HV_WINDOWS_AVD_TLBI_CALL: {
            ack = HV_WINDOWS_AVD_TLBI_ACK;
            const struct gen3_dart_target *target = &gen3_targets[GEN3_SLOT_AVD];
            if (regs[1] >= 3ULL && regs[1] != 0xFFFFULL) {
                status = -2;
            } else if (target->valid) {
                status = gen3_flush_sid_range(target, regs[1], 3ULL);
            }
            break;
        }
        case HV_WINDOWS_AVE_TLBI_CALL: {
            ack = HV_WINDOWS_AVE_TLBI_ACK;
            const struct gen3_dart_target *target = &gen3_targets[GEN3_SLOT_AVE];
            if (regs[1] >= 16ULL && regs[1] != 0xFFFFULL) {
                status = -2;
            } else if (target->valid) {
                status = gen3_flush_sid_range(target, regs[1], 16ULL);
            }
            break;
        }
        default:
            return false;
    }

    regs[0] = ack;
    regs[1] = (u64)status;
    regs[2] = 0;
    regs[3] = 0;
    return true;
}
