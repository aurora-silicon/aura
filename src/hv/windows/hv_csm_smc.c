/* SPDX-License-Identifier: MIT */
/*
 * Optional J516c legacy-boot telemetry. The BSP owns a fresh RTKit session.
 * The guest cannot select a key, supply a pointer or set fan targets.
 */
#include "hv.h"
#include "smc.h"
#include "smp.h"
#include "soc.h"
#include "utils.h"

static smc_dev_t *controller;
static bool failed;
static u64 next_read;

bool hv_csm_power_available(void)
{
    return chip_id == T6031 && board_id == 0x46 && smp_id() == boot_cpu_idx;
}

#ifdef AURA_CSM_BOOST
/* Never take over a manual fan or accept a guest-supplied target. Only the
 * exact, validated F<n>Mx float may be sent. A failed transition disarms
 * boost until a fresh session, with best-effort rollback of both controls. */
#define FAN_TEST 0x46747374u /* Ftst */
static const u32 mode_keys[2] = {0x46304d64u, 0x46314d64u};   /* F0Md, F1Md */
static const u32 target_keys[2] = {0x46305467u, 0x46315467u}; /* F0Tg, F1Tg */
static const u32 max_keys[2] = {0x46304d78u, 0x46314d78u};    /* F0Mx, F1Mx */
static const u32 min_keys[2] = {0x46304d6eu, 0x46314d6eu};    /* F0Mn, F1Mn */
static struct {
    bool disabled, unlocked;
    u8 owned;
    u64 unlock_deadline, cool_deadline, ramp_deadline;
} boost;

static bool command_ok(int ret)
{
    if (ret < 0)
        failed = true;
    return ret == 0;
}

static bool width_ok(u32 key, u8 expected)
{
    u8 size = 0;
    return command_ok(smc_key_size(controller, key, &size)) && size == expected;
}

static bool release_fans(void)
{
    bool ok = true;
    if (!boost.owned && !boost.unlocked)
        return true;

    for (u32 i = 0; i < 2; i++) {
        if (!(boost.owned & BIT(i)))
            continue;
        if (command_ok(smc_write_u8(controller, mode_keys[i], 0)))
            boost.owned &= ~BIT(i);
        else
            ok = false;
    }
    if (boost.unlocked) {
        if (command_ok(smc_write_u8(controller, FAN_TEST, 0)))
            boost.unlocked = false;
        else
            ok = false;
    }
    boost.cool_deadline = 0;
    /* J516c acknowledges the writes before the mode registers change.
     * Bound the confirmation window and never retry a timed-out command. */
    u64 until = timeout_calculate(500000);
    bool confirmed = false;
    while (ok && !failed && !timeout_expired(until)) {
        u8 left = 0xff, right = 0xff;
        if (!command_ok(smc_read_key(controller, mode_keys[0], &left, 1)) ||
            !command_ok(smc_read_key(controller, mode_keys[1], &right, 1)))
            break;
        if ((left == 0 || left == 3) && (right == 0 || right == 3)) {
            confirmed = true;
            break;
        }
        mdelay(10);
    }
    ok = ok && confirmed;
    printf("HV: CSM fan release %s\n", ok ? "verified" : "unconfirmed");
    if (!ok)
        boost.disabled = true;
    return ok;
}

static bool fan_limits(u32 i, u32 actual, u32 *max)
{
    u32 min = 0;
    if (!width_ok(mode_keys[i], 1) || !width_ok(target_keys[i], 4) ||
        !width_ok(max_keys[i], 4) || !width_ok(min_keys[i], 4) ||
        !command_ok(smc_read_key(controller, min_keys[i], &min, 4)) ||
        !command_ok(smc_read_key(controller, max_keys[i], max, 4)))
        return false;

    /* Positive IEEE-754 encodings are ordered. J516c bounds are deliberately
     * narrower than the generic 0..20000 RPM telemetry range. */
    return min >= 0x43fa0000 && min < *max && *max >= 0x457a0000 && *max <= 0x45fa0000 &&
           actual > 0 && actual <= 8000; /* 500 <= min < max, 4000 <= max <= 8000 */
}

static bool read_float(const char name[5], u32 scale, u32 *value);

static bool boost_step(u32 hot, u32 mode0, u32 mode1, u64 data, u64 flags, u64 limits)
{
    u32 max[2] = {0};
    if (boost.disabled)
        return false;
    /* The SMC can reclaim both fans during a sustained boost. In system
     * mode it rejects manual-mode writes. Relinquish ownership, preserve
     * the observed system status and never try to override that decision. */
    if (boost.owned == 3 && mode0 == 3 && mode1 == 3) {
        boost = (typeof(boost)){.disabled = true};
        printf("HV: CSM fan boost ended by SMC, both fans in system mode\n");
        return false;
    }
    if (failed || !hot || (flags & 0x3c0) != 0x3c0) {
        if (boost.owned || boost.unlocked)
            goto abort;
        return false;
    }

    if (boost.owned == 3) {
        if (mode0 != 1 || mode1 != 1)
            goto abort;
        /* The SMC can return the previous target immediately after an
         * acknowledged write. Verify on the following polls and confirm
         * actual rotor speed independently before reporting a boost. */
        bool at_speed = true;
        for (u32 i = 0; i < 2; i++) {
            u32 target = 0;
            u32 rpm = (u16)(data >> (32 + 16 * i));
            u32 limit = (u16)(limits >> (16 * i));
            if (!read_float(i ? "F1Tg" : "F0Tg", 1, &target))
                goto abort;
            if (rpm * 10 < limit * 8 || target + 1 < limit || target > limit + 1) {
                if (timeout_expired(boost.ramp_deadline)) {
                    printf("HV: CSM fan %u missed target (actual %u, target %u, max %u)\n",
                           i, rpm, target, limit);
                    goto abort;
                }
                at_speed = false;
            }
        }
        if (hot > 650)
            boost.cool_deadline = 0;
        else if (!boost.cool_deadline)
            boost.cool_deadline = timeout_calculate(20000000);
        else if (timeout_expired(boost.cool_deadline)) {
            release_fans();
            return false;
        }
        return at_speed;
    }
    if (hot < 750) {
        if (boost.unlocked)
            release_fans();
        return false;
    }
    if (boost.unlocked && timeout_expired(boost.unlock_deadline))
        goto abort;
    if (mode0 == 3 || mode1 == 3) {
        if (!boost.unlocked) {
            if (mode0 != 3 || mode1 != 3 || !width_ok(FAN_TEST, 1) ||
                !fan_limits(0, (u16)(data >> 32), &max[0]) ||
                !fan_limits(1, (u16)(data >> 48), &max[1]))
                goto abort;
            boost.unlocked = true;
            boost.unlock_deadline = timeout_calculate(10000000);
            if (!command_ok(smc_write_u8(controller, FAN_TEST, 1)))
                goto abort;
        }
        return false; /* sample again on the next poll, do not block the BSP */
    }

    if (mode0 != 0 || mode1 != 0 || !fan_limits(0, (u16)(data >> 32), &max[0]) ||
        !fan_limits(1, (u16)(data >> 48), &max[1]))
        goto abort;

    for (u32 i = 0; i < 2; i++) {
        boost.owned |= BIT(i); /* include an uncertain write in rollback */
        if (!command_ok(smc_write_u8(controller, mode_keys[i], 1)) ||
            !command_ok(smc_write_u32(controller, target_keys[i], max[i])))
            goto abort;
    }
    boost.ramp_deadline = timeout_calculate(16000000);
    return false;

abort:
    printf("HV: CSM fan boost disarmed (modes %u/%u, owned %u)\n", mode0, mode1, boost.owned);
    boost.disabled = true;
    release_fans();
    return false;
}
#endif

void hv_csm_power_close(void)
{
    if (!hv_csm_power_available())
        return;
#ifdef AURA_CSM_BOOST
    release_fans();
    boost = (typeof(boost)){0};
#endif
    smc_shutdown_timed(controller, 100000);
    controller = NULL;
    next_read = 0;
    failed = false;
}

static bool read_sensor(const char name[5], u32 width, u32 *value)
{
    if (failed)
        return false;
    u32 key = ((u32)name[0] << 24) | ((u32)name[1] << 16) | ((u32)name[2] << 8) | name[3];
    *value = 0;
    int ret = smc_read_key(controller, key, value, width);
    /* A missing key only invalidates its field. Stop on a transport failure
     * so a late response can never alias a reused four-bit message ID. */
    if (ret < 0)
        failed = true;
    return ret == 0;
}

/* SMC flt is little-endian binary32. EL2 cannot use FP/SIMD registers. */
static bool read_float(const char name[5], u32 scale, u32 *value)
{
    u32 raw;
    if (!read_sensor(name, 4, &raw))
        return false;
    if (!raw) {
        *value = 0;
        return true;
    }
    u32 exponent = raw >> 23; /* includes sign, rejecting negative numbers */
    if (exponent < 117 || exponent > 141)
        return false;
    u32 shift = 150 - exponent;
    u64 significand = (raw & 0x7fffff) | 0x800000;
    *value = (significand * scale + BIT(shift - 1)) >> shift;
    return true;
}

void hv_csm_power_read(u64 *out)
{
    /* Match Glass's live CPU/GPU sensor list. Tf*6 are latched peaks. */
    static const char temps[][5] = {"TVD0", "TCMb", "Tp0b", "Tp2A", "Tp05", "Tp00", "Tp01",
                                    "Te05", "Tf04", "Tf14", "Tf24", "Tf34", "Tf44", "Tg04",
                                    "Tg0C", "Tg16", "Tg21", "Tg33", "Tg0f"};
    static const char fans[][5] = {"F0Ac", "F1Ac", "F0Mx", "F1Mx"};
    u32 v, hottest = 0, mode0 = 0xff, mode1 = 0xff;
    u64 flags = 0, data = 0, limits = 0;

    out[0] = out[1] = out[2] = 0;
    if (failed || (next_read && !timeout_expired(next_read)))
        return;
    next_read = timeout_calculate(1000000);
    if (!controller) {
        controller = smc_init_timed(300000);
        if (!controller) {
            failed = true;
            return;
        }
        smc_set_timeout(controller, 10000);
    }

    /* x1 low 16 bits are independent validity flags. The next four bytes
     * are percent, AC online, charging and verified automatic fan mode. */
    if (read_sensor("BUIC", 1, &v) && v <= 100)
        flags |= BIT(0) | ((u64)v << 16);
    if (read_sensor("CHIS", 4, &v))
        flags |= BIT(1) | ((u64)!!v << 24);
    if (read_sensor("CHSC", 1, &v) && v <= 1)
        flags |= BIT(2) | ((u64)v << 32);
    /* APM DX reserves bit 15 for minutes and FFFF for unknown. Only use
     * a live SMC discharge estimate, never a guess based on percentage. */
    if ((flags & (BIT(1) | BIT(24) | BIT(32))) == BIT(1) &&
        read_sensor("B0TE", 2, &v) && v && v < 0x7fff)
        limits |= (u64)v << 32;
    if (read_sensor("B0AT", 2, &v) && v >= 2332 && v <= 3732) {
        flags |= BIT(5);
        data |= (u64)(u16)(v - 2732) << 16;
    }
    for (u32 i = 0; i < ARRAY_SIZE(temps); i++)
        if (read_float(temps[i], 10, &v) && v >= 150 && v <= 1450 && v > hottest)
            hottest = v;
    if (hottest) {
        flags |= BIT(4);
        data |= hottest;
    }
    /* x2 holds two signed deci-C values and the two tachometers.
     * x3 holds both hardware RPM limits. All slots are 16 bits. */
    if (read_sensor("FNum", 1, &v) && v == 2) {
        if (read_sensor("F0Md", 1, &mode0) && read_sensor("F1Md", 1, &mode1) &&
            (mode0 == 0 || mode0 == 3) && (mode1 == 0 || mode1 == 3))
            flags |= BIT(3) | BIT(40);
        for (u32 i = 0; i < ARRAY_SIZE(fans); i++) {
            if (!read_float(fans[i], 1, &v) || v > 20000 || (i >= 2 && !v))
                continue;
            flags |= BIT(6 + i);
            if (i < 2)
                data |= (u64)v << (32 + 16 * i);
            else
                limits |= (u64)v << (16 * (i - 2));
        }
    }
#ifdef AURA_CSM_BOOST
    if (boost_step(hottest, mode0, mode1, data, flags, limits))
        flags = (flags & ~(0xffULL << 40)) | BIT(3) | BIT(41);
    else if (boost.unlocked || boost.owned)
        flags &= ~(BIT(3) | BIT(40));
#endif
    if (!failed) {
        out[0] = flags;
        out[1] = data;
        out[2] = limits;
    }
}
