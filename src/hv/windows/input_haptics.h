/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Portable MTP Force Touch click physics and haptic actuator waveform shaping.
 *
 * Wire report IDs (0x21 mode, 0x22 press, 0x23 release, 0x53 play) and
 * pressure-click hysteresis / motion elevation heuristics.
 */

#ifndef INPUT_HAPTICS_H
#define INPUT_HAPTICS_H

#include "types.h"

/* MTP actuator HID reports */
#define APPLE_TAPTIC_REPORT_MODE       0x21U
#define APPLE_TAPTIC_PRESS_WAVEFORM    0x22U
#define APPLE_TAPTIC_RELEASE_WAVEFORM  0x23U
#define APPLE_TAPTIC_PLAY_WAVEFORM     0x53U

#define APPLE_TAPTIC_WAVEFORM_MIN_BODY 3U
#define APPLE_TAPTIC_WAVEFORM_MAX_BODY 63U
#define APPLE_TAPTIC_PLAY_REPORT_MAX   (1U + APPLE_TAPTIC_WAVEFORM_MAX_BODY)
#define APPLE_TAPTIC_WF_HDR_LEN        3U
#define APPLE_TAPTIC_WF_TONE_LEN       5U

/* Click actuation / firmness presets (matches Windows 0x0D:0xB0 1..3) */
#define APPLE_HAPTIC_CLICK_LIGHT       1U
#define APPLE_HAPTIC_CLICK_MEDIUM      2U
#define APPLE_HAPTIC_CLICK_FIRM        3U

#define APPLE_HAPTIC_INTENSITY_DEFAULT 50U
#define APPLE_HAPTIC_INTENSITY_MAX     100U

/* Force Touch thresholds in MTP raw pressure units (Medium baseline) */
#define APPLE_HAPTIC_PRESS_THR_DEFAULT    120U
#define APPLE_HAPTIC_RELEASE_THR_DEFAULT  75U
#define APPLE_HAPTIC_DEEP_THR_DEFAULT     500U
#define APPLE_HAPTIC_DEEP_REL_THR_DEFAULT 350U

#define APPLE_HAPTIC_MAX_CONTACTS 16U

/* Windows 11 SimpleHapticsController Manual Trigger ordinals (0x0A:0x03..0x07) */
#define APPLE_HAPTIC_ORDINAL_NONE    1U
#define APPLE_HAPTIC_ORDINAL_STOP    2U
#define APPLE_HAPTIC_ORDINAL_CLICK   3U
#define APPLE_HAPTIC_ORDINAL_BUZZ    4U
#define APPLE_HAPTIC_ORDINAL_RUMBLE  5U
#define APPLE_HAPTIC_ORDINAL_PRESS   6U
#define APPLE_HAPTIC_ORDINAL_RELEASE 7U

typedef enum _APPLE_HAPTIC_EVENT {
    AppleHapticEventNone = 0,
    AppleHapticEventPress,
    AppleHapticEventRelease,
    AppleHapticEventDeepPress,
    AppleHapticEventDeepRelease
} APPLE_HAPTIC_EVENT;

typedef struct _APPLE_HAPTIC_CONTACT {
    uint8_t Slot;
    int32_t X;
    int32_t Y;
    uint32_t Pressure;
} APPLE_HAPTIC_CONTACT;

typedef struct _APPLE_HAPTIC_STATE {
    /* User configuration */
    uint8_t Enabled;
    uint8_t Intensity;         /* 0..100 (0=muted, 50=1.0x baseline) */
    uint8_t ClickLevel;        /* 1=Light, 2=Medium, 3=Firm */
    uint8_t SilentClick;       /* 0/1: hushed tones + softer click */
    uint8_t ForceClickEnabled; /* 0/1: Stage 2 deep click detent */
    uint8_t HostModeActive;    /* 0/1: actuator switched to 0x21 = 1 */

    /* Factory actuator waveforms captured from GET_FEATURE 0x22 / 0x23 */
    uint8_t PressBody[APPLE_TAPTIC_WAVEFORM_MAX_BODY];
    size_t PressBodyLength;
    uint8_t ReleaseBody[APPLE_TAPTIC_WAVEFORM_MAX_BODY];
    size_t ReleaseBodyLength;

    /* Force Touch EMA & click state machine */
    uint32_t FiltMax;
    uint32_t FiltTop2;
    uint8_t ButtonDown;
    uint8_t DeepDown;
    uint8_t Collective;

    /* Motion & multi-finger gesture threshold elevation */
    uint64_t LastFrameMs;
    uint64_t SingleDecayStartMs;
    uint32_t SinglePeakBoost;
    uint32_t SingleBoostPermille;
    uint64_t GestureHoldUntilMs;
    uint32_t GestureBoostPermille;
    uint32_t PressBoostPermille;
    uint32_t StationaryPressure;
    uint16_t ActiveMask;
    uint8_t PrevCount;
    int32_t PrevX[APPLE_HAPTIC_MAX_CONTACTS];
    int32_t PrevY[APPLE_HAPTIC_MAX_CONTACTS];
    int32_t OriginX[APPLE_HAPTIC_MAX_CONTACTS];
    int32_t OriginY[APPLE_HAPTIC_MAX_CONTACTS];

    /* Diagnostics counters */
    uint32_t ClicksPlayed;
    uint32_t DeepClicksPlayed;
    uint32_t ManualTriggersPlayed;
} APPLE_HAPTIC_STATE;

void AppleTrackpadHapticsReset(APPLE_HAPTIC_STATE *State);

void AppleTrackpadHapticsResetForce(APPLE_HAPTIC_STATE *State);

void AppleTrackpadHapticsConfigure(APPLE_HAPTIC_STATE *State, int Enabled, uint8_t Intensity,
                                   uint8_t ClickLevel, int SilentClick, int ForceClickEnabled);

/* Store a factory press (0x22) or release (0x23) waveform body (without the
 * leading report ID byte). Returns 1 on success, 0 on invalid body. */
int AppleTrackpadHapticsStoreFactoryWaveform(APPLE_HAPTIC_STATE *State, uint8_t ReportId,
                                             const uint8_t *Body, size_t BodyLength);

/* Advance Force Touch click detection by one frame using ONLY non-palm
 * (confident) contacts. Returns any click/release/deep-click transition. */
APPLE_HAPTIC_EVENT AppleTrackpadHapticsStepForce(APPLE_HAPTIC_STATE *State,
                                                 const APPLE_HAPTIC_CONTACT *Contacts,
                                                 size_t ContactCount, uint32_t ResX, uint32_t ResY,
                                                 uint64_t NowMs);

/* Build an MTP actuator OUTPUT 0x53 report for a click event.
 * Returns the total packet length (including leading 0x53), or 0 if feedback
 * is muted/disabled (Intensity == 0 or !Enabled). */
size_t AppleTrackpadHapticsBuildPlayReport(const APPLE_HAPTIC_STATE *State,
                                           APPLE_HAPTIC_EVENT Event, uint8_t OverrideIntensity,
                                           int UseOverrideIntensity,
                                           uint8_t Output[APPLE_TAPTIC_PLAY_REPORT_MAX]);

/* Translate a Windows 11 SimpleHapticsController Manual Trigger (Report 0x43)
 * output payload into an actuator OUTPUT 0x53 report. Returns packet length,
 * or 0 if ordinal is NONE/STOP/muted/invalid. */
size_t AppleTrackpadHapticsBuildManualTriggerReport(const APPLE_HAPTIC_STATE *State,
                                                    const uint8_t *TriggerReport,
                                                    size_t TriggerReportLength,
                                                    uint8_t Output[APPLE_TAPTIC_PLAY_REPORT_MAX]);

#endif /* INPUT_HAPTICS_H */
