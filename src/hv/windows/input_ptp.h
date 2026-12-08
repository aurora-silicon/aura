/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Portable MTP trackpad to Windows Precision Touchpad (PTP) contact translator.
 * Emits M6IN v1.1 Report ID 5 (50 bytes: 5 contacts x 9 bytes + ScanTime + Count + Button).
 * Integer arithmetic only: the carrier never touches guest FP registers.
 */

#ifndef INPUT_PTP_H
#define INPUT_PTP_H

#include "types.h"

#define APPLE_TRACKPAD_PRECISION_MAX_CONTACTS         5U
#define APPLE_TRACKPAD_PRECISION_REPORT_ID            5U /* INPUT_RID_PTP */
#define APPLE_TRACKPAD_PRECISION_CONTACT_LENGTH       9U
#define APPLE_TRACKPAD_PRECISION_REPORT_LENGTH        50U
#define APPLE_TRACKPAD_SENSOR_DIMENSIONS_REPORT_ID    0xd9U
#define APPLE_TRACKPAD_PALM_PATH_ID_COUNT             256U
#define APPLE_TRACKPAD_PALM_BITMAP_BYTES              (APPLE_TRACKPAD_PALM_PATH_ID_COUNT / 8U)
#define APPLE_TRACKPAD_PALM_CLASS_TOOL_MAJOR_DEFAULT  0U
#define APPLE_TRACKPAD_PALM_LARGE_TOOL_MAJOR_DEFAULT  2200U
#define APPLE_TRACKPAD_PALM_TOUCH_MAJOR_DEFAULT       1000U
#define APPLE_TRACKPAD_PALM_TYPING_DELAY_MS_DEFAULT   300U
#define APPLE_TRACKPAD_PALM_EDGE_ZONE_PERCENT_DEFAULT 10U

typedef struct _APPLE_TRACKPAD_PRECISION_SLOT {
    int Active;
    int16_t RawX;
    int16_t RawY;
    uint8_t HasPathId;
    uint8_t PathId;
    uint8_t IsPalm;
} APPLE_TRACKPAD_PRECISION_SLOT;

typedef struct _APPLE_TRACKPAD_PRECISION_STATE {
    APPLE_TRACKPAD_PRECISION_SLOT Slots[APPLE_TRACKPAD_PRECISION_MAX_CONTACTS];
    uint8_t InputMode;
    uint8_t SurfaceEnabled;
    uint8_t ButtonEnabled;
    uint32_t WidthHundredthsMm;
    uint32_t HeightHundredthsMm;
    int16_t RawMinX;
    int16_t RawMinY;
    int16_t RawMaxX;
    int16_t RawMaxY;
    uint8_t TapToClickEnabled;
    uint8_t ButtonDisabled;
    uint8_t TapCandidate;
    uint8_t TapPreviousContactCount;
    uint8_t TapReleasePending;
    uint16_t TapStartScanTime100us;
    uint16_t TapMaxTime100us;
    uint16_t TapMaxDistanceRaw;
    int16_t TapStartRawX;
    int16_t TapStartRawY;
    uint8_t PalmRejectionEnabled;
    uint8_t MtpTouchStatesDetected;
    uint8_t PhysicalButtonHeld;
    uint8_t HasKeyActivity;
    uint16_t PalmClassToolMajor;
    uint16_t PalmLargeToolMajor;
    uint16_t PalmTouchMajor;
    uint16_t PalmTypingDelayMs;
    uint8_t PalmEdgeZonePercent;
    uint8_t PalmLatchedBitmap[APPLE_TRACKPAD_PALM_BITMAP_BYTES];
    uint8_t PalmClassedBitmap[APPLE_TRACKPAD_PALM_BITMAP_BYTES];
    uint8_t ConfidentSeenBitmap[APPLE_TRACKPAD_PALM_BITMAP_BYTES];
    uint64_t LastKeyActivityMs;
    uint32_t PalmClassRejections;
    uint32_t PalmAreaRejections;
    uint32_t PalmTypingRejections;
    uint32_t PalmClicksSuppressed;
    /* Windows 11 Haptic Precision Touchpad feature state */
    uint8_t HapticsEnabled;
    uint8_t HapticIntensity;    /* 0..100 */
    uint8_t HapticClickLevel;   /* 1..3 */
    uint8_t HostButtonOverride; /* 1 when Force Touch engine owns Button 1 */
    uint8_t HostButtonDown;     /* Force Touch Stage-1 button state */
    /* Per-frame snapshot of confident on-surface contacts for Force Touch */
    uint8_t LastConfidentCount;
    uint8_t LastConfidentSlots[APPLE_TRACKPAD_PRECISION_MAX_CONTACTS];
    int16_t LastConfidentX[APPLE_TRACKPAD_PRECISION_MAX_CONTACTS];
    int16_t LastConfidentY[APPLE_TRACKPAD_PRECISION_MAX_CONTACTS];
    uint16_t LastConfidentPressure[APPLE_TRACKPAD_PRECISION_MAX_CONTACTS];
} APPLE_TRACKPAD_PRECISION_STATE;

typedef enum _APPLE_TRACKPAD_PRECISION_STATUS {
    AppleTrackpadPrecisionSuccess = 0,
    AppleTrackpadPrecisionInvalidArgument,
    AppleTrackpadPrecisionInvalidReport,
    AppleTrackpadPrecisionBufferTooSmall,
    AppleTrackpadPrecisionUnsupportedReport
} APPLE_TRACKPAD_PRECISION_STATUS;

void AppleTrackpadPrecisionReset(APPLE_TRACKPAD_PRECISION_STATE *State);

APPLE_TRACKPAD_PRECISION_STATUS AppleTrackpadPrecisionSetDimensions(
    APPLE_TRACKPAD_PRECISION_STATE *State, const uint8_t *DimensionsReport,
    size_t DimensionsReportLength);

void AppleTrackpadPrecisionConfigureTap(APPLE_TRACKPAD_PRECISION_STATE *State, int Enabled,
                                        uint16_t MaxTime100us, uint16_t MaxDistanceRaw,
                                        int ButtonDisabled);

void AppleTrackpadPrecisionConfigurePalm(APPLE_TRACKPAD_PRECISION_STATE *State, int Enabled,
                                         uint16_t ClassToolMajor, uint16_t LargeToolMajor,
                                         uint16_t TouchMajor, uint16_t TypingDelayMs,
                                         uint8_t EdgeZonePercent);

void AppleTrackpadPrecisionConfigureHaptics(APPLE_TRACKPAD_PRECISION_STATE *State, int Enabled,
                                            uint8_t Intensity, uint8_t ClickLevel);

void AppleTrackpadPrecisionSetSelective(APPLE_TRACKPAD_PRECISION_STATE *State, int SurfaceEnabled,
                                        int ButtonEnabled);

void AppleTrackpadPrecisionSetHostButton(APPLE_TRACKPAD_PRECISION_STATE *State, int OverrideEnabled,
                                         int ButtonDown);

void AppleTrackpadPrecisionNotifyKeyActivity(APPLE_TRACKPAD_PRECISION_STATE *State, uint64_t NowMs);

void AppleTrackpadPrecisionResetPalmState(APPLE_TRACKPAD_PRECISION_STATE *State);

int AppleTrackpadPrecisionTakeTapRelease(APPLE_TRACKPAD_PRECISION_STATE *State);

APPLE_TRACKPAD_PRECISION_STATUS AppleTrackpadPrecisionTranslateMtpAtTime(
    APPLE_TRACKPAD_PRECISION_STATE *State, const uint8_t *AppleReport, size_t AppleReportLength,
    uint16_t ScanTime100us, uint64_t NowMs,
    uint8_t PrecisionReport[APPLE_TRACKPAD_PRECISION_REPORT_LENGTH]);

#endif /* INPUT_PTP_H */
