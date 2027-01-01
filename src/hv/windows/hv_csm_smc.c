/* SPDX-License-Identifier: MIT */
/*
 * Optional legacy-boot battery and fan SMC telemetry for fanned laptops.
 * The BSP owns a fresh RTKit session discovered via live ADT (/arm-io/smc)
 * and runtime SMC key probing (BUIC + FNum >= 1).
 * The guest cannot select a key, supply a pointer or set fan targets.
 */
#include "adt.h"
#include "hv.h"
#include "smc.h"
#include "smp.h"
#include "utils.h"

static smc_dev_t *controller;
static bool failed;
static u64 next_read;
/* 0 = unprobed, 1 = runtime-supported (BUIC + FNum >= 1), -1 = unsupported. */
static int probe_state;

static bool csm_smc_adt_present(void)
{
    return adt && adt_path_offset(adt, "/arm-io/smc") >= 0;
}

static bool probe_smc_support(smc_dev_t *smc)
{
    u8 buic = 0, fnum = 0;

    if (smc_read_key(smc, 0x42554943u, &buic, 1) != 0 || buic > 100u)
        return false;
    if (smc_read_key(smc, 0x464e756du, &fnum, 1) != 0 || fnum < 1u)
        return false;
    return true;
}

bool hv_csm_power_probed(void)
{
    if (boot_cpu_idx < 0 || smp_id() != boot_cpu_idx)
        return false;
    return controller != NULL || probe_state > 0;
}

bool hv_csm_power_available(void)
{
    if (boot_cpu_idx < 0 || smp_id() != boot_cpu_idx)
        return false;
    if (controller)
        return true;
    if (probe_state != 0)
        return probe_state > 0;
    if (!csm_smc_adt_present())
        return false;

    smc_dev_t *s = smc_init_timed(300000);
    if (!s) {
        probe_state = -1;
        return false;
    }
    smc_set_timeout(s, 10000);
    bool ok = probe_smc_support(s);
    smc_shutdown_timed(s, 100000);
    probe_state = ok ? 1 : -1;
    return ok;
}

#ifdef AURA_CSM_BOOST
/* Never take over a manual fan or accept a guest-supplied target. Only the
 * exact, validated F<n>Mx float may be sent. A failed transition disarms
 * boost until a fresh session, with best-effort rollback of both controls. */
#define FAN_TEST 0x46747374u                                  /* Ftst */
static const u32 mode_keys[2] = {0x46304d64u, 0x46314d64u};   /* F0Md, F1Md */
static const u32 target_keys[2] = {0x46305467u, 0x46315467u}; /* F0Tg, F1Tg */
static const u32 max_keys[2] = {0x46304d78u, 0x46314d78u};    /* F0Mx, F1Mx */
static const u32 min_keys[2] = {0x46304d6eu, 0x46314d6eu};    /* F0Mn, F1Mn */
static struct {
    bool disabled, unlocked, saw_auto, spinup, stopped, cold, unconfirmed;
    u8 owned, reclaimed;
    u32 maximum[2];
    u32 poll;
    u64 relock_deadline;
    u64 unlock_deadline, spin_deadline, confirm_deadline, cool_deadline, ramp_deadline;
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

/* During unlock either fan can reach automatic mode first. Once both
 * have switched, remember each return to system mode for the entire
 * session. Ftst is shared and cannot be written after either takeover. */
static void observe_modes(u32 left, u32 right)
{
    if (boost.unlocked && !left && !right)
        boost.saw_auto = true;
    if (!boost.owned && !boost.saw_auto)
        return;

    u8 reclaimed = (left == 3 ? BIT(0) : 0) | (right == 3 ? BIT(1) : 0);
    if (reclaimed && !boost.reclaimed) {
        boost.disabled = true;
        if (reclaimed == 3)
            printf("HV: CSM fan boost ended by SMC, both fans in system mode\n");
        else
            printf("HV: CSM fan boost ended by SMC, partial takeover\n");
    }
    boost.reclaimed |= reclaimed;
}

static bool live_modes(u8 mode[2])
{
    for (u32 i = 0; i < 2; i++) {
        if (failed || !width_ok(mode_keys[i], 1) ||
            !command_ok(smc_read_key(controller, mode_keys[i], &mode[i], 1)) ||
            (mode[i] != 0 && mode[i] != 1 && mode[i] != 3))
            return false;
    }
    observe_modes(mode[0], mode[1]);
    return true;
}

/* The telemetry sample can be stale by the time we finish reading the
 * tachometers and limits. Check the pair immediately before each write.
 * Mode writes can be acknowledged before the new mode is visible. */
static bool can_acquire(bool system)
{
    u8 test = 0xff, mode[2];
    if (failed || !width_ok(FAN_TEST, 1) ||
        !command_ok(smc_read_key(controller, FAN_TEST, &test, 1)) || test != boost.unlocked ||
        !live_modes(mode) || boost.reclaimed)
        return false;
    for (u32 i = 0; i < 2; i++) {
        if (mode[i] != (system ? 3 : 0) && !(mode[i] == 1 && (boost.owned & BIT(i))))
            return false;
    }
    return true;
}

/* J516c can acknowledge a relock before Ftst clears. During a guest
 * session poll once per power sample. Only terminal close can wait here.
 * No command is repeated, even on a transport failure. */
static void release_fans(bool closing)
{
    if (!boost.relock_deadline) {
        if (!boost.owned && !boost.unlocked)
            return;
        if (!controller || failed)
            goto unconfirmed;
        bool rejected = false;
        u8 mode[2];
        for (u32 i = 0; i < 2; i++) {
            if (!(boost.owned & BIT(i)) || (boost.reclaimed & BIT(i)))
                continue;
            if (!live_modes(mode))
                goto unconfirmed;
            if (!(boost.reclaimed & BIT(i)) &&
                !command_ok(smc_write_u8(controller, mode_keys[i], 0)))
                rejected = true;
        }
        if (boost.unlocked && !boost.reclaimed) {
            if (failed || !width_ok(FAN_TEST, 1) || !live_modes(mode))
                goto unconfirmed;
            if (!boost.reclaimed && !command_ok(smc_write_u8(controller, FAN_TEST, 0)))
                goto unconfirmed;
        }
        /* Finish the peer rollback on a key rejection, but never let a
         * stale automatic sample override a failed release command. */
        if (failed || rejected)
            goto unconfirmed;
        boost.relock_deadline = timeout_calculate(6000000);
        boost.unlock_deadline = boost.spin_deadline = boost.confirm_deadline = 0;
        boost.cool_deadline = boost.ramp_deadline = 0;
        boost.cold = boost.stopped = boost.spinup = boost.saw_auto = false;
    }

    while (controller && !failed) {
        u8 left = 0xff, right = 0xff, test = boost.unlocked ? 0xff : 0;
        if (!width_ok(mode_keys[0], 1) || !width_ok(mode_keys[1], 1) ||
            !command_ok(smc_read_key(controller, mode_keys[0], &left, 1)) ||
            !command_ok(smc_read_key(controller, mode_keys[1], &right, 1)) ||
            (boost.unlocked &&
             (!width_ok(FAN_TEST, 1) || !command_ok(smc_read_key(controller, FAN_TEST, &test, 1)))))
            break;
        if (!test && (left == 0 || left == 3) && (right == 0 || right == 3)) {
            boost.relock_deadline = 0;
            boost.owned = 0;
            boost.unlocked = false;
            printf("HV: CSM fan release verified\n");
            return;
        }
        if (timeout_expired(boost.relock_deadline))
            break;
        if (!closing)
            return;
        mdelay(20);
    }

unconfirmed:
    boost.disabled = true;
    boost.unconfirmed = true;
    boost.relock_deadline = boost.unlock_deadline = boost.spin_deadline = 0;
    boost.confirm_deadline = boost.cool_deadline = boost.ramp_deadline = 0;
    boost.owned = 0;
    boost.unlocked = boost.cold = boost.stopped = boost.spinup = boost.saw_auto = false;
    printf("HV: CSM fan release unconfirmed\n");
}

static bool fan_limits(u32 i, u32 *max)
{
    u32 min = 0;
    if (!width_ok(mode_keys[i], 1) || !width_ok(target_keys[i], 4) || !width_ok(max_keys[i], 4) ||
        !width_ok(min_keys[i], 4) || !command_ok(smc_read_key(controller, min_keys[i], &min, 4)) ||
        !command_ok(smc_read_key(controller, max_keys[i], max, 4)))
        return false;

    /* Positive IEEE-754 encodings are ordered. J516c bounds are deliberately
     * narrower than the generic 0..20000 RPM telemetry range. */
    /* 500 <= min < max, 4000 <= max <= 8000 */
    return min >= 0x43fa0000 && min < *max && *max >= 0x457a0000 && *max <= 0x45fa0000;
}

static bool read_float(const char name[5], u32 scale, u32 *value);

static bool boost_step(u32 hot, u32 mode0, u32 mode1, u64 data, u64 flags, u64 limits)
{
    u32 max[2] = {0};
    boost.poll++;
    if (boost.relock_deadline) {
        release_fans(false);
        return false;
    }
    if (boost.disabled)
        return false;
    observe_modes(mode0, mode1);
    if (boost.reclaimed) {
        release_fans(false);
        return false;
    }
    if (failed || !hot || (flags & 0x3c0) != 0x3c0 || !width_ok(0x464e756du, 1) || /* FNum */
        !width_ok(0x46304163u, 4) || !width_ok(0x46314163u, 4) ||                  /* F0Ac, F1Ac */
        !width_ok(mode_keys[0], 1) || !width_ok(mode_keys[1], 1)) {
        boost.spinup = true;
        boost.stopped = false;
        if (boost.owned || boost.unlocked)
            goto abort;
        return false;
    }

    const bool ac = (flags & (BIT(1) | BIT(24))) == (BIT(1) | BIT(24));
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
            if (!fan_limits(i, &max[i]) || max[i] != boost.maximum[i] || limit < 4000 ||
                limit > 8000 || !read_float(i ? "F1Tg" : "F0Tg", 1, &target))
                goto abort;
            if (rpm * 10 < limit * 8 || target + 1 < limit || target > limit + 1) {
                if (timeout_expired(boost.ramp_deadline)) {
                    printf("HV: CSM fan %u missed target (actual %u, target %u, max %u)\n", i, rpm,
                           target, limit);
                    goto abort;
                }
                at_speed = false;
            }
        }
        /* Keep the nine-degree gap to the stopped-fan start point.
         * The original 20 s dwell and all release checks still apply. */
        if (hot > (ac ? 590u : 650u))
            boost.cool_deadline = 0;
        else if (!boost.cool_deadline)
            boost.cool_deadline = timeout_calculate(20000000);
        else if (timeout_expired(boost.cool_deadline)) {
            release_fans(false);
            return false;
        }
        return at_speed;
    }
    u32 rpm0 = (u16)(data >> 32), rpm1 = (u16)(data >> 48);
    bool stopped = !rpm0 && !rpm1 && mode0 == 3 && mode1 == 3;
    bool stable_stop = stopped && boost.stopped;
    boost.stopped = stopped;
    if (rpm0 < 1000 || rpm1 < 1000) {
        boost.spinup = true;
        boost.confirm_deadline = 0;
    }
    /* On the powered J516c, request cooling while the chip is still
     * below the stopped-rotor throttle. Mu keeps the conservative worker
     * budget until both tachometers actually report movement. */
    u32 start = stable_stop ? 740 : 750;
    u32 cancel = 700;
    if (ac) {
        start = stable_stop ? 680 : 690;
        cancel = 620;
    }
    if (hot < (boost.unlocked ? cancel : start)) {
        if (boost.unlocked) {
            if (boost.cold)
                printf("HV: CSM wake cancel poll=%u hot=%u rpm=%u/%u\n", boost.poll, hot, rpm0,
                       rpm1);
            release_fans(false);
        }
        return false;
    }
    if (rpm0 > 8000 || rpm1 > 8000 || (mode0 != 0 && mode0 != 3) || (mode1 != 0 && mode1 != 3))
        goto abort;

    if (boost.unlocked) {
        /* Both rotors must reach speed within the original spin window.
         * Only the next consecutive good sample may cross its boundary. */
        if (timeout_expired(boost.spin_deadline ? boost.spin_deadline : boost.unlock_deadline) &&
            (!boost.confirm_deadline || timeout_expired(boost.confirm_deadline)))
            goto abort;
        if (!boost.saw_auto && (mode0 == 3 || mode1 == 3))
            return false;
        if (mode0 != mode1)
            goto abort;
        u8 test = 0;
        if (!command_ok(smc_read_key(controller, FAN_TEST, &test, 1)) || test != 1)
            goto abort;
        /* Switching to automatic mode and accelerating the rotors are
         * separate operations. Neither wait may restart on a later poll. */
        if (boost.cold && !boost.spin_deadline) {
            boost.spin_deadline = timeout_calculate(10000000);
            boost.spinup = true;
            printf("HV: CSM wake automatic poll=%u hot=%u rpm=%u/%u\n", boost.poll, hot, rpm0,
                   rpm1);
        }
    } else if (mode0 != mode1) {
        goto abort;
    }

    if (!boost.unlocked && stable_stop) {
        /* The J516c SMC starts both rotors itself after Ftst. Verify the
         * two system-mode idle samples and zero targets before requesting
         * this transition. No manual writes are allowed at zero speed. */
        u32 target0 = ~0u, target1 = ~0u;
        if (!width_ok(target_keys[0], 4) || !width_ok(target_keys[1], 4) ||
            !command_ok(smc_read_key(controller, target_keys[0], &target0, 4)) ||
            !command_ok(smc_read_key(controller, target_keys[1], &target1, 4)))
            goto abort;
        if (target0 || target1) {
            boost.spinup = true;
            return false;
        }
        boost.cold = true;
    } else {
        if (rpm0 < 1000 || rpm1 < 1000) {
            boost.spinup = true;
            return false;
        }
        if (boost.spinup) {
            boost.spinup = false;
            if (boost.cold)
                boost.confirm_deadline = timeout_calculate(2000000);
            printf("HV: CSM fans spinning, deferring acquisition for one poll\n");
            return false;
        }
    }
    if (!fan_limits(0, &max[0]) || !fan_limits(1, &max[1]))
        goto abort;
    if (mode0 == 3) {
        if (!can_acquire(true))
            goto abort;
        boost.unlocked = true;
        boost.unlock_deadline = timeout_calculate(10000000);
        if (!command_ok(smc_write_u8(controller, FAN_TEST, 1)))
            goto abort;
        if (boost.cold)
            printf("HV: CSM wake system poll=%u hot=%u rpm=0/0\n", boost.poll, hot);
        return false;
    }

    for (u32 i = 0; i < 2; i++) {
        if (!can_acquire(false))
            goto abort;
        boost.maximum[i] = max[i];
        boost.owned |= BIT(i); /* include an uncertain write in rollback */
        if (!command_ok(smc_write_u8(controller, mode_keys[i], 1)) || !can_acquire(false) ||
            !command_ok(smc_write_u32(controller, target_keys[i], max[i])))
            goto abort;
    }
    if (boost.cold)
        printf("HV: CSM wake manual poll=%u hot=%u rpm=%u/%u\n", boost.poll, hot, rpm0, rpm1);
    boost.cold = false;
    boost.ramp_deadline = timeout_calculate(16000000);
    return false;

abort:
    printf("HV: CSM fan boost disarmed (modes %u/%u, owned %u)\n", mode0, mode1, boost.owned);
    boost.disabled = true;
    release_fans(false);
    return false;
}
#endif

bool hv_csm_power_close(void)
{
    if (boot_cpu_idx < 0 || smp_id() != boot_cpu_idx)
        return false;
    if (!controller) {
        next_read = 0;
        failed = false;
        return csm_smc_adt_present() && probe_state >= 0;
    }
#ifdef AURA_CSM_BOOST
    release_fans(true);
    boost = (typeof(boost)){0};
#endif
    smc_shutdown_timed(controller, 100000);
    controller = NULL;
    next_read = 0;
    failed = false;
    return true;
}

static bool read_sensor(const char name[5], u32 width, u32 *value)
{
    if (failed)
        return false;
    u32 key = ((u32)name[0] << 24) | ((u32)name[1] << 16) | ((u32)name[2] << 8) | name[3];
    u32 raw = 0;
    int ret = smc_read_key(controller, key, &raw, width);
    /* A missing key only invalidates its field. Stop on a transport failure
     * so a late response can never alias a reused four-bit message ID. */
    if (ret < 0)
        failed = true;
    if (ret != 0)
        return false;
    *value = raw;
    return true;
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
    if (boot_cpu_idx < 0 || smp_id() != boot_cpu_idx || failed || probe_state < 0 ||
        !csm_smc_adt_present() || (next_read && !timeout_expired(next_read)))
        return;
    next_read = timeout_calculate(1000000);
    if (!controller) {
        controller = smc_init_timed(300000);
        if (!controller) {
            failed = true;
            if (probe_state == 0)
                probe_state = -1;
            return;
        }
        smc_set_timeout(controller, 10000);
        if (probe_state == 0) {
            if (!probe_smc_support(controller)) {
                probe_state = -1;
                smc_shutdown_timed(controller, 100000);
                controller = NULL;
                return;
            }
            probe_state = 1;
        }
    }

    /* x1 low 16 bits are independent validity flags. The next four bytes
     * are percent, AC online, charging and verified automatic fan mode. */
    if (read_sensor("BUIC", 1, &v) && v <= 100)
        flags |= BIT(0) | ((u64)v << 16);
    if (read_sensor("CHIS", 4, &v))
        flags |= BIT(1) | ((u64) !!v << 24);
    if (read_sensor("CHSC", 1, &v) && v <= 1)
        flags |= BIT(2) | ((u64)v << 32);
    /* APM DX reserves bit 15 for minutes and FFFF for unknown. Only use
     * a live SMC discharge estimate, never a guess based on percentage. */
    if ((flags & (BIT(1) | BIT(24) | BIT(32))) == BIT(1) && read_sensor("B0TE", 2, &v) && v &&
        v < 0x7fff)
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
    u32 fnum = 0;
    if (read_sensor("FNum", 1, &fnum) && (fnum == 1 || fnum == 2)) {
        if (fnum == 2) {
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
        } else {
            if (read_sensor("F0Md", 1, &mode0) && (mode0 == 0 || mode0 == 3))
                flags |= BIT(3) | BIT(40);
            if (read_float("F0Ac", 1, &v) && v <= 20000) {
                flags |= BIT(6);
                data |= (u64)v << 32;
            }
            if (read_float("F0Mx", 1, &v) && v > 0 && v <= 20000) {
                flags |= BIT(8);
                limits |= (u64)v;
            }
        }
    }
#ifdef AURA_CSM_BOOST
    if (fnum == 2 || boost.owned || boost.unlocked || boost.relock_deadline) {
        if (boost_step(hottest, mode0, mode1, data, flags, limits))
            flags = (flags & ~(0xffULL << 40)) | BIT(3) | BIT(41);
        else if (boost.unlocked || boost.owned || boost.unconfirmed)
            flags &= ~(BIT(3) | BIT(40));
    }
#endif
    if (!failed) {
        out[0] = flags;
        out[1] = data;
        out[2] = limits;
    }
}
