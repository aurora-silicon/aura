/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Portable MTP Force Touch click physics and haptic actuator waveform shaping.
 * Integer arithmetic only: the carrier never touches guest FP registers.
 */

#include "input_haptics.h"

#include <string.h>

#define APPLE_HAPTIC_FALLBACK_SOFTNESS         0x90U
#define APPLE_HAPTIC_FALLBACK_PRESS_STRENGTH   0x28U
#define APPLE_HAPTIC_FALLBACK_RELEASE_STRENGTH 0x16U

#define APPLE_HAPTIC_FORCE_EMA_PREV_NUM 1U
#define APPLE_HAPTIC_FORCE_EMA_NEW_NUM  3U
#define APPLE_HAPTIC_FORCE_EMA_DEN      4U
#define APPLE_HAPTIC_COLLECTIVE_NUM     3U
#define APPLE_HAPTIC_COLLECTIVE_DEN     2U

/* Motion & multi-finger gesture threshold elevation (permille = 1000 == 1.0x) */
#define APPLE_HAPTIC_PERMILLE                1000U
#define APPLE_HAPTIC_MOTION_TRAVEL_MIN_10UM  200U /* 2.0 mm */
#define APPLE_HAPTIC_MOTION_SPEED_MIN_MM_S   15U
#define APPLE_HAPTIC_MOTION_SPEED_MAX_MM_S   100U
#define APPLE_HAPTIC_MOTION_SINGLE_MAX_BOOST 1500U /* +1.5x -> 2.5x */
#define APPLE_HAPTIC_MOTION_SINGLE_DECAY_MS  50ULL

#define APPLE_HAPTIC_GESTURE_TRAVEL_MIN_10UM 250U /* 2.5 mm */
#define APPLE_HAPTIC_GESTURE_SPEED_MIN_MM_S  8U
#define APPLE_HAPTIC_GESTURE_BASE_BOOST      2500U /* +2.5x -> 3.5x */
#define APPLE_HAPTIC_GESTURE_EXTRA_FINGER    500U  /* +0.5x per finger > 2 */
#define APPLE_HAPTIC_GESTURE_MAX_BOOST       4000U /* +4.0x -> 5.0x */
#define APPLE_HAPTIC_GESTURE_HOLD_MS         150ULL

#define APPLE_HAPTIC_STATIONARY_EXTRA_FINGER 500U  /* +0.5x per finger > 2 */
#define APPLE_HAPTIC_STATIONARY_MAX_BOOST    2000U /* +2.0x -> 3.0x */

#define APPLE_HAPTIC_FRAME_DT_MAX_MS 100ULL
#define APPLE_HAPTIC_DELTA_MAX_10UM  20000U /* 200 mm clamp */

static const uint8_t kFallbackPressBody[18] = {
    0x01U, APPLE_HAPTIC_FALLBACK_PRESS_STRENGTH, APPLE_HAPTIC_FALLBACK_SOFTNESS,
    0x03U, 0x02U, 0x22U, 0x48U, 0x49U,
    0x01U, 0x04U, 0x60U, 0x17U, 0x2dU,
    0x03U, 0x02U, 0x18U, 0x32U, 0x1eU,
};

static const uint8_t kFallbackDeepBody[13] = {
    0x01U, APPLE_HAPTIC_FALLBACK_PRESS_STRENGTH, APPLE_HAPTIC_FALLBACK_SOFTNESS,
    0x01U, 0x07U, 0x18U, 0x18U, 0x4fU,
    0x02U, 0x02U, 0x60U, 0x0cU, 0x25U,
};

static const uint8_t kFallbackReleaseBody[3] = {
    0x01U, APPLE_HAPTIC_FALLBACK_RELEASE_STRENGTH, APPLE_HAPTIC_FALLBACK_SOFTNESS,
};

static uint8_t ScaleByteClamp(uint8_t Base, uint32_t Num, uint32_t Den)
{
    uint32_t scaled;

    if (Base == 0U || Num == 0U || Den == 0U)
        return 0U;
    scaled = ((uint32_t)Base * Num + Den / 2U) / Den;
    if (scaled < 1U)
        scaled = 1U;
    if (scaled > 255U)
        scaled = 255U;
    return (uint8_t)scaled;
}

static uint16_t ScaleThreshold(uint16_t Base, uint8_t ClickLevel)
{
    uint32_t scaled;

    if (Base == 0U)
        return 0U;
    switch (ClickLevel) {
        case APPLE_HAPTIC_CLICK_LIGHT:
            scaled = ((uint32_t)Base * 17U + 10U) / 20U;
            break;
        case APPLE_HAPTIC_CLICK_FIRM:
            scaled = ((uint32_t)Base * 13U + 5U) / 10U;
            break;
        case APPLE_HAPTIC_CLICK_MEDIUM:
        default:
            scaled = Base;
            break;
    }
    return scaled > UINT16_MAX ? UINT16_MAX : (uint16_t)scaled;
}

static uint32_t IntegerSqrt(uint32_t Value)
{
    uint32_t root = 0U;
    uint32_t bit = 1U << 30;

    while (bit > Value)
        bit >>= 2;
    while (bit != 0U) {
        if (Value >= root + bit) {
            Value -= root + bit;
            root = (root >> 1) + bit;
        } else {
            root >>= 1;
        }
        bit >>= 2;
    }
    return root;
}

static uint32_t Delta10um(int32_t A, int32_t B, uint32_t Res)
{
    uint64_t diff;
    uint64_t scaled;

    if (Res == 0U)
        return 0U;
    diff = A >= B ? (uint64_t)((int64_t)A - (int64_t)B) : (uint64_t)((int64_t)B - (int64_t)A);
    scaled = (diff * 100ULL) / Res;
    return scaled > APPLE_HAPTIC_DELTA_MAX_10UM ? APPLE_HAPTIC_DELTA_MAX_10UM : (uint32_t)scaled;
}

void AppleTrackpadHapticsReset(APPLE_HAPTIC_STATE *State)
{
    if (State == NULL)
        return;
    memset(State, 0, sizeof(*State));
    State->Enabled = 1U;
    State->Intensity = APPLE_HAPTIC_INTENSITY_DEFAULT;
    State->ClickLevel = APPLE_HAPTIC_CLICK_MEDIUM;
    State->SilentClick = 0U;
    State->ForceClickEnabled = 1U;
}

void AppleTrackpadHapticsResetForce(APPLE_HAPTIC_STATE *State)
{
    if (State == NULL)
        return;
    State->FiltMax = 0U;
    State->FiltTop2 = 0U;
    State->ButtonDown = 0U;
    State->DeepDown = 0U;
    State->Collective = 0U;
    State->LastFrameMs = 0ULL;
    State->SingleDecayStartMs = 0ULL;
    State->SinglePeakBoost = 0U;
    State->SingleBoostPermille = 0U;
    State->GestureHoldUntilMs = 0ULL;
    State->GestureBoostPermille = 0U;
    State->PressBoostPermille = 0U;
    State->StationaryPressure = 0U;
    State->ActiveMask = 0U;
    State->PrevCount = 0U;
    memset(State->PrevX, 0, sizeof(State->PrevX));
    memset(State->PrevY, 0, sizeof(State->PrevY));
    memset(State->OriginX, 0, sizeof(State->OriginX));
    memset(State->OriginY, 0, sizeof(State->OriginY));
}

void AppleTrackpadHapticsConfigure(APPLE_HAPTIC_STATE *State, int Enabled, uint8_t Intensity,
                                   uint8_t ClickLevel, int SilentClick, int ForceClickEnabled)
{
    if (State == NULL)
        return;
    State->Enabled = Enabled != 0 ? 1U : 0U;
    State->Intensity = Intensity <= APPLE_HAPTIC_INTENSITY_MAX ? Intensity
                                                               : APPLE_HAPTIC_INTENSITY_MAX;
    if (ClickLevel >= APPLE_HAPTIC_CLICK_LIGHT && ClickLevel <= APPLE_HAPTIC_CLICK_FIRM)
        State->ClickLevel = ClickLevel;
    State->SilentClick = SilentClick != 0 ? 1U : 0U;
    State->ForceClickEnabled = ForceClickEnabled != 0 ? 1U : 0U;
}

int AppleTrackpadHapticsStoreFactoryWaveform(APPLE_HAPTIC_STATE *State, uint8_t ReportId,
                                             const uint8_t *Body, size_t BodyLength)
{
    if (State == NULL || Body == NULL || BodyLength < APPLE_TAPTIC_WAVEFORM_MIN_BODY ||
        BodyLength > APPLE_TAPTIC_WAVEFORM_MAX_BODY || Body[1] == 0U)
        return 0;

    if (ReportId == APPLE_TAPTIC_PRESS_WAVEFORM) {
        memcpy(State->PressBody, Body, BodyLength);
        State->PressBodyLength = BodyLength;
        return 1;
    }
    if (ReportId == APPLE_TAPTIC_RELEASE_WAVEFORM) {
        memcpy(State->ReleaseBody, Body, BodyLength);
        State->ReleaseBodyLength = BodyLength;
        return 1;
    }
    return 0;
}

static void UpdateMotionState(APPLE_HAPTIC_STATE *State, const APPLE_HAPTIC_CONTACT *Contacts,
                              size_t ContactCount, uint32_t ResX, uint32_t ResY, uint64_t NowMs)
{
    size_t i;
    size_t validCount = 0U;
    uint16_t newMask = 0U;
    uint32_t movingGesture = 0U;
    uint32_t maxSpeed = 0U;
    uint32_t maxStationaryPressure = 0U;
    uint32_t countBoost = 0U;
    uint32_t targetSingle = 0U;
    uint64_t prevFrameMs = State->LastFrameMs;
    uint64_t dtMs = 0ULL;
    int validDt;
    int enteringMulti;
    int leavingMulti;
    int reanchor;

    for (i = 0U; i < ContactCount; i++) {
        if (Contacts[i].Slot < APPLE_HAPTIC_MAX_CONTACTS)
            validCount++;
    }
    if (validCount == 0U) {
        State->SingleDecayStartMs = 0ULL;
        State->SinglePeakBoost = 0U;
        State->SingleBoostPermille = 0U;
        State->GestureHoldUntilMs = 0ULL;
        State->GestureBoostPermille = 0U;
        State->PressBoostPermille = 0U;
        State->StationaryPressure = 0U;
        State->ActiveMask = 0U;
        State->PrevCount = 0U;
        State->LastFrameMs = NowMs;
        return;
    }

    enteringMulti = State->PrevCount < 2U && validCount >= 2U && NowMs >= State->GestureHoldUntilMs;
    leavingMulti = State->PrevCount >= 2U && validCount < 2U;
    reanchor = enteringMulti || leavingMulti;
    if (reanchor) {
        State->SingleBoostPermille = 0U;
        State->SinglePeakBoost = 0U;
        State->SingleDecayStartMs = 0ULL;
    }
    if (leavingMulti) {
        State->GestureBoostPermille = 0U;
        State->GestureHoldUntilMs = 0ULL;
    }

    validDt = prevFrameMs != 0ULL && NowMs > prevFrameMs &&
              (NowMs - prevFrameMs) <= APPLE_HAPTIC_FRAME_DT_MAX_MS;
    if (validDt)
        dtMs = NowMs - prevFrameMs;
    State->LastFrameMs = NowMs;

    for (i = 0U; i < ContactCount; i++) {
        const APPLE_HAPTIC_CONTACT *c = &Contacts[i];
        uint32_t speedMmS = 0U;
        uint32_t travel10um = 0U;
        int known;

        if (c->Slot >= APPLE_HAPTIC_MAX_CONTACTS)
            continue;
        newMask = (uint16_t)(newMask | (uint16_t)(1U << c->Slot));
        known = (State->ActiveMask & (uint16_t)(1U << c->Slot)) != 0U;
        if (!known || reanchor) {
            State->OriginX[c->Slot] = c->X;
            State->OriginY[c->Slot] = c->Y;
        }
        if (known && validDt && ResX != 0U && ResY != 0U) {
            uint32_t dx = Delta10um(c->X, State->PrevX[c->Slot], ResX);
            uint32_t dy = Delta10um(c->Y, State->PrevY[c->Slot], ResY);
            uint32_t dist10um = IntegerSqrt(dx * dx + dy * dy);
            uint64_t spd = ((uint64_t)dist10um * 10ULL) / dtMs;

            speedMmS = spd > 100000ULL ? 100000U : (uint32_t)spd;
        }
        if (known && !reanchor && ResX != 0U && ResY != 0U) {
            uint32_t tx = Delta10um(c->X, State->OriginX[c->Slot], ResX);
            uint32_t ty = Delta10um(c->Y, State->OriginY[c->Slot], ResY);

            travel10um = IntegerSqrt(tx * tx + ty * ty);
        }

        State->PrevX[c->Slot] = c->X;
        State->PrevY[c->Slot] = c->Y;

        if (travel10um >= APPLE_HAPTIC_MOTION_TRAVEL_MIN_10UM && speedMmS > maxSpeed)
            maxSpeed = speedMmS;
        if (travel10um >= APPLE_HAPTIC_GESTURE_TRAVEL_MIN_10UM &&
            speedMmS >= APPLE_HAPTIC_GESTURE_SPEED_MIN_MM_S)
            movingGesture++;
        if (speedMmS < APPLE_HAPTIC_MOTION_SPEED_MIN_MM_S &&
            travel10um < APPLE_HAPTIC_GESTURE_TRAVEL_MIN_10UM &&
            c->Pressure > maxStationaryPressure)
            maxStationaryPressure = c->Pressure;
    }

    State->ActiveMask = newMask;
    State->PrevCount = validCount > 255U ? 255U : (uint8_t)validCount;
    State->StationaryPressure = maxStationaryPressure;

    if (validCount >= 3U) {
        uint32_t extra = (uint32_t)(validCount - 2U) * APPLE_HAPTIC_STATIONARY_EXTRA_FINGER;
        countBoost = extra > APPLE_HAPTIC_STATIONARY_MAX_BOOST ? APPLE_HAPTIC_STATIONARY_MAX_BOOST
                                                               : extra;
    }

    if (maxSpeed > APPLE_HAPTIC_MOTION_SPEED_MIN_MM_S) {
        uint32_t clamped = maxSpeed > APPLE_HAPTIC_MOTION_SPEED_MAX_MM_S
                               ? APPLE_HAPTIC_MOTION_SPEED_MAX_MM_S
                               : maxSpeed;
        uint32_t num =
            (clamped - APPLE_HAPTIC_MOTION_SPEED_MIN_MM_S) * APPLE_HAPTIC_MOTION_SINGLE_MAX_BOOST;
        uint32_t den = APPLE_HAPTIC_MOTION_SPEED_MAX_MM_S - APPLE_HAPTIC_MOTION_SPEED_MIN_MM_S;

        targetSingle = (num + den / 2U) / den;
    }

    if (targetSingle >= State->SingleBoostPermille) {
        State->SingleBoostPermille = targetSingle;
        State->SinglePeakBoost = targetSingle;
        State->SingleDecayStartMs = 0ULL;
    } else if (State->SingleBoostPermille > 0U) {
        uint64_t elapsed;
        uint32_t decayed;

        if (State->SingleDecayStartMs == 0ULL) {
            State->SingleDecayStartMs = prevFrameMs != 0ULL ? prevFrameMs : NowMs;
            State->SinglePeakBoost = State->SingleBoostPermille;
        }
        elapsed = NowMs > State->SingleDecayStartMs ? NowMs - State->SingleDecayStartMs : 0ULL;
        if (elapsed >= APPLE_HAPTIC_MOTION_SINGLE_DECAY_MS) {
            decayed = 0U;
        } else {
            uint64_t rem = APPLE_HAPTIC_MOTION_SINGLE_DECAY_MS - elapsed;
            decayed = (uint32_t)(((uint64_t)State->SinglePeakBoost * rem) /
                                 APPLE_HAPTIC_MOTION_SINGLE_DECAY_MS);
        }
        if (targetSingle >= decayed) {
            State->SingleBoostPermille = targetSingle;
            State->SinglePeakBoost = targetSingle;
            State->SingleDecayStartMs = 0ULL;
        } else {
            State->SingleBoostPermille = decayed;
        }
    }

    if (movingGesture >= 2U) {
        uint32_t gBoost = APPLE_HAPTIC_GESTURE_BASE_BOOST +
                          (movingGesture - 2U) * APPLE_HAPTIC_GESTURE_EXTRA_FINGER;
        if (gBoost > APPLE_HAPTIC_GESTURE_MAX_BOOST)
            gBoost = APPLE_HAPTIC_GESTURE_MAX_BOOST;
        if (gBoost > State->GestureBoostPermille)
            State->GestureBoostPermille = gBoost;
        State->GestureHoldUntilMs = NowMs + APPLE_HAPTIC_GESTURE_HOLD_MS;
    } else if (NowMs >= State->GestureHoldUntilMs) {
        State->GestureBoostPermille = 0U;
        State->GestureHoldUntilMs = 0ULL;
    }

    State->PressBoostPermille = countBoost;
    if (State->SingleBoostPermille > State->PressBoostPermille)
        State->PressBoostPermille = State->SingleBoostPermille;
    if (State->GestureBoostPermille > State->PressBoostPermille)
        State->PressBoostPermille = State->GestureBoostPermille;
}

APPLE_HAPTIC_EVENT AppleTrackpadHapticsStepForce(APPLE_HAPTIC_STATE *State,
                                                 const APPLE_HAPTIC_CONTACT *Contacts,
                                                 size_t ContactCount, uint32_t ResX, uint32_t ResY,
                                                 uint64_t NowMs)
{
    uint32_t maxP = 0U;
    uint32_t secondP = 0U;
    uint32_t top2;
    uint16_t basePressThr;
    uint16_t pressThr;
    uint16_t releaseThr;
    uint16_t deepThr;
    uint16_t deepRelThr;
    uint32_t collectiveThr;
    uint32_t colReleaseThr;
    size_t i;

    if (State == NULL)
        return AppleHapticEventNone;

    UpdateMotionState(State, Contacts, ContactCount, ResX, ResY, NowMs);

    for (i = 0U; i < ContactCount; i++) {
        uint32_t p = Contacts[i].Pressure > UINT16_MAX ? UINT16_MAX : Contacts[i].Pressure;

        if (p >= maxP) {
            secondP = maxP;
            maxP = p;
        } else if (p > secondP) {
            secondP = p;
        }
    }
    top2 = maxP + secondP;

    if (ContactCount == 0U) {
        State->FiltMax = 0U;
        State->FiltTop2 = 0U;
    } else {
        State->FiltMax = (APPLE_HAPTIC_FORCE_EMA_PREV_NUM * State->FiltMax +
                          APPLE_HAPTIC_FORCE_EMA_NEW_NUM * maxP + APPLE_HAPTIC_FORCE_EMA_DEN / 2U) /
                         APPLE_HAPTIC_FORCE_EMA_DEN;
        State->FiltTop2 =
            (APPLE_HAPTIC_FORCE_EMA_PREV_NUM * State->FiltTop2 +
             APPLE_HAPTIC_FORCE_EMA_NEW_NUM * top2 + APPLE_HAPTIC_FORCE_EMA_DEN / 2U) /
            APPLE_HAPTIC_FORCE_EMA_DEN;
    }

    basePressThr = ScaleThreshold(APPLE_HAPTIC_PRESS_THR_DEFAULT, State->ClickLevel);
    releaseThr = ScaleThreshold(APPLE_HAPTIC_RELEASE_THR_DEFAULT, State->ClickLevel);
    if (releaseThr >= basePressThr)
        releaseThr = basePressThr > 0U ? (uint16_t)(basePressThr - 1U) : 0U;

    /* Apply motion/gesture boost only before button-down and only when no
     * stationary finger is pressing deliberately past baseline. */
    pressThr = basePressThr;
    if (!State->ButtonDown && State->PressBoostPermille > 0U &&
        State->StationaryPressure < basePressThr) {
        uint64_t boosted =
            ((uint64_t)basePressThr * (uint64_t)(APPLE_HAPTIC_PERMILLE + State->PressBoostPermille) +
             APPLE_HAPTIC_PERMILLE / 2ULL) /
            APPLE_HAPTIC_PERMILLE;
        pressThr = boosted > UINT16_MAX ? UINT16_MAX : (uint16_t)boosted;
    }

    collectiveThr =
        ((uint32_t)pressThr * APPLE_HAPTIC_COLLECTIVE_NUM + APPLE_HAPTIC_COLLECTIVE_DEN / 2U) /
        APPLE_HAPTIC_COLLECTIVE_DEN;
    if (collectiveThr < 2U * (uint32_t)releaseThr + 1U)
        collectiveThr = 2U * (uint32_t)releaseThr + 1U;
    colReleaseThr =
        ((uint32_t)releaseThr * APPLE_HAPTIC_COLLECTIVE_NUM + APPLE_HAPTIC_COLLECTIVE_DEN / 2U) /
        APPLE_HAPTIC_COLLECTIVE_DEN;
    if (colReleaseThr >= collectiveThr)
        colReleaseThr = collectiveThr - 1U;

    deepThr = State->ForceClickEnabled
                  ? ScaleThreshold(APPLE_HAPTIC_DEEP_THR_DEFAULT, State->ClickLevel)
                  : 0U;
    deepRelThr = State->ForceClickEnabled
                     ? ScaleThreshold(APPLE_HAPTIC_DEEP_REL_THR_DEFAULT, State->ClickLevel)
                     : 0U;
    if (deepThr > 0U && deepRelThr >= deepThr)
        deepRelThr = (uint16_t)(deepThr - 1U);

    if (!State->ButtonDown) {
        if (ContactCount == 0U)
            return AppleHapticEventNone;
        if (State->FiltMax >= pressThr) {
            State->ButtonDown = 1U;
            State->Collective = 0U;
            return AppleHapticEventPress;
        }
        if (ContactCount >= 2U && State->FiltTop2 >= collectiveThr) {
            State->ButtonDown = 1U;
            State->Collective = 1U;
            return AppleHapticEventPress;
        }
        return AppleHapticEventNone;
    }

    if (State->FiltMax <= releaseThr && (!State->Collective || State->FiltTop2 <= colReleaseThr)) {
        State->ButtonDown = 0U;
        State->DeepDown = 0U;
        State->Collective = 0U;
        if (State->FiltTop2 > top2)
            State->FiltTop2 = top2;
        return AppleHapticEventRelease;
    }

    if (State->Collective)
        return AppleHapticEventNone;

    if (!State->DeepDown) {
        if (deepThr != 0U && State->FiltMax >= deepThr) {
            State->DeepDown = 1U;
            return AppleHapticEventDeepPress;
        }
    } else if (deepThr == 0U || State->FiltMax <= deepRelThr) {
        State->DeepDown = 0U;
        return AppleHapticEventDeepRelease;
    }

    return AppleHapticEventNone;
}

static uint8_t ApplyIntensityAndLevel(uint8_t BaseStrength, APPLE_HAPTIC_EVENT Event,
                                      uint8_t Intensity, uint8_t ClickLevel, int SilentClick)
{
    uint32_t levelNum = 100U;
    uint32_t intNum;
    uint32_t scaled;

    if (BaseStrength == 0U || Intensity == 0U)
        return 0U;

    if (Event == AppleHapticEventDeepPress) {
        /* 1.375x press strength baseline for Stage 2 deep click */
        BaseStrength = ScaleByteClamp(BaseStrength, 11U, 8U);
    }

    if (ClickLevel == APPLE_HAPTIC_CLICK_LIGHT) {
        levelNum = 85U;
    } else if (ClickLevel == APPLE_HAPTIC_CLICK_FIRM) {
        levelNum =
            (Event == AppleHapticEventRelease || Event == AppleHapticEventDeepRelease) ? 120U
                                                                                       : 130U;
    }

    /* Intensity curve: 50 -> 1.00x baseline,
     * 1..49 -> 0.35x..0.99x, 51..100 -> 1.01x..1.65x. */
    if (Intensity <= 50U) {
        intNum = 35U + ((uint32_t)(Intensity - 1U) * 65U + 24U) / 49U;
    } else {
        intNum = 100U + ((uint32_t)(Intensity - 50U) * 65U + 25U) / 50U;
    }

    scaled = ((uint32_t)BaseStrength * levelNum * intNum + 5000U) / 10000U;
    if (SilentClick)
        scaled = (scaled * 55U + 50U) / 100U;
    if (scaled < 1U)
        scaled = 1U;
    if (scaled > 255U)
        scaled = 255U;
    return (uint8_t)scaled;
}

size_t AppleTrackpadHapticsBuildPlayReport(const APPLE_HAPTIC_STATE *State,
                                           APPLE_HAPTIC_EVENT Event, uint8_t OverrideIntensity,
                                           int UseOverrideIntensity,
                                           uint8_t Output[APPLE_TAPTIC_PLAY_REPORT_MAX])
{
    const uint8_t *srcBody;
    size_t bodyLen;
    uint8_t intensity;
    uint8_t baseStrength;
    uint8_t softness;
    uint8_t shapedStrength;
    size_t off;

    if (State == NULL || Output == NULL || Event == AppleHapticEventNone)
        return 0U;
    if (!State->Enabled && !UseOverrideIntensity)
        return 0U;

    intensity = UseOverrideIntensity ? OverrideIntensity : State->Intensity;
    if (intensity > APPLE_HAPTIC_INTENSITY_MAX)
        intensity = APPLE_HAPTIC_INTENSITY_MAX;
    if (intensity == 0U)
        return 0U;

    if (Event == AppleHapticEventPress) {
        if (State->PressBodyLength >= APPLE_TAPTIC_WAVEFORM_MIN_BODY) {
            srcBody = State->PressBody;
            bodyLen = State->PressBodyLength;
        } else {
            srcBody = kFallbackPressBody;
            bodyLen = sizeof(kFallbackPressBody);
        }
        baseStrength = srcBody[1];
        softness = srcBody[2];
    } else if (Event == AppleHapticEventRelease || Event == AppleHapticEventDeepRelease) {
        if (State->ReleaseBodyLength >= APPLE_TAPTIC_WAVEFORM_MIN_BODY) {
            srcBody = State->ReleaseBody;
            bodyLen = State->ReleaseBodyLength;
        } else {
            srcBody = kFallbackReleaseBody;
            bodyLen = sizeof(kFallbackReleaseBody);
        }
        baseStrength = srcBody[1];
        softness = srcBody[2];
    } else if (Event == AppleHapticEventDeepPress) {
        srcBody = kFallbackDeepBody;
        bodyLen = sizeof(kFallbackDeepBody);
        baseStrength = State->PressBodyLength >= APPLE_TAPTIC_WAVEFORM_MIN_BODY
                           ? State->PressBody[1]
                           : APPLE_HAPTIC_FALLBACK_PRESS_STRENGTH;
        softness = State->PressBodyLength >= APPLE_TAPTIC_WAVEFORM_MIN_BODY
                       ? State->PressBody[2]
                       : APPLE_HAPTIC_FALLBACK_SOFTNESS;
    } else {
        return 0U;
    }

    shapedStrength = ApplyIntensityAndLevel(baseStrength, Event, intensity, State->ClickLevel,
                                            State->SilentClick != 0U);
    if (shapedStrength == 0U)
        return 0U;

    Output[0] = APPLE_TAPTIC_PLAY_WAVEFORM;
    memcpy(Output + 1U, srcBody, bodyLen);
    Output[2] = shapedStrength;
    Output[3] = softness;

    /* Shape optional 5-byte tone records after the 3-byte header. */
    if (bodyLen > APPLE_TAPTIC_WF_HDR_LEN &&
        ((bodyLen - APPLE_TAPTIC_WF_HDR_LEN) % APPLE_TAPTIC_WF_TONE_LEN) == 0U) {
        for (off = APPLE_TAPTIC_WF_HDR_LEN; off < bodyLen; off += APPLE_TAPTIC_WF_TONE_LEN) {
            uint8_t *amp = &Output[1U + off + 1U];

            if (*amp == 0U)
                continue;
            if (State->SilentClick) {
                *amp = 0U;
            } else if (State->ClickLevel == APPLE_HAPTIC_CLICK_LIGHT) {
                if (Event == AppleHapticEventPress)
                    *amp = 0U;
                else if (Event == AppleHapticEventDeepPress)
                    *amp = (uint8_t)(*amp / 2U);
            } else if (State->ClickLevel == APPLE_HAPTIC_CLICK_FIRM) {
                *amp = (Event == AppleHapticEventRelease || Event == AppleHapticEventDeepRelease)
                           ? ScaleByteClamp(*amp, 6U, 5U)
                           : ScaleByteClamp(*amp, 13U, 10U);
            }
        }
    }

    return 1U + bodyLen;
}

size_t AppleTrackpadHapticsBuildManualTriggerReport(const APPLE_HAPTIC_STATE *State,
                                                    const uint8_t *TriggerReport,
                                                    size_t TriggerReportLength,
                                                    uint8_t Output[APPLE_TAPTIC_PLAY_REPORT_MAX])
{
    uint8_t ordinal;
    uint8_t intensity;
    APPLE_HAPTIC_EVENT event;

    if (State == NULL || TriggerReport == NULL || Output == NULL || TriggerReportLength < 3U)
        return 0U;

    ordinal = TriggerReport[1];
    intensity = TriggerReport[2];
    if (intensity == 0U)
        return 0U;

    switch (ordinal) {
        case APPLE_HAPTIC_ORDINAL_CLICK:
        case APPLE_HAPTIC_ORDINAL_PRESS:
            event = AppleHapticEventPress;
            break;
        case APPLE_HAPTIC_ORDINAL_RELEASE:
            event = AppleHapticEventRelease;
            break;
        case APPLE_HAPTIC_ORDINAL_BUZZ:
        case APPLE_HAPTIC_ORDINAL_RUMBLE:
            event = AppleHapticEventDeepPress;
            break;
        case APPLE_HAPTIC_ORDINAL_NONE:
        case APPLE_HAPTIC_ORDINAL_STOP:
        default:
            return 0U;
    }

    return AppleTrackpadHapticsBuildPlayReport(State, event, intensity, 1, Output);
}
