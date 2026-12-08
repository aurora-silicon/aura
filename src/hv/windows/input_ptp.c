/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Portable MTP trackpad to Windows Precision Touchpad (PTP) contact translator.
 * Emits M6IN v1.1 Report ID 5 (50 bytes). Integer arithmetic only.
 */

#include "input_ptp.h"

#include <string.h>

#define APPLE_TRACKPAD_MTP_REPORT_ID          0x75U
#define APPLE_TRACKPAD_MTP_HEADER_LENGTH      38U
#define APPLE_TRACKPAD_FINGER_LENGTH          30U
#define APPLE_TRACKPAD_MTP_FINGER_COUNT_OFF   22U
#define APPLE_TRACKPAD_MTP_BUTTONS_OFF        23U
#define APPLE_TRACKPAD_MTP_FIRST_FINGER_OFF   38U
#define APPLE_TRACKPAD_FINGER_UNKNOWN1_OFFSET 0U
#define APPLE_TRACKPAD_FINGER_UNKNOWN2_OFFSET 2U
#define APPLE_TRACKPAD_FINGER_X_OFFSET        4U
#define APPLE_TRACKPAD_FINGER_Y_OFFSET        6U
#define APPLE_TRACKPAD_FINGER_TOOL_MAJOR_OFF  12U
#define APPLE_TRACKPAD_FINGER_TOUCH_MAJOR_OFF 18U
#define APPLE_TRACKPAD_FINGER_TOUCH_MINOR_OFF 20U
#define APPLE_TRACKPAD_FINGER_PRESSURE_OFFSET 26U
#define APPLE_TRACKPAD_MTP_STATE_NONE         0U
#define APPLE_TRACKPAD_MTP_STATE_START        1U
#define APPLE_TRACKPAD_MTP_STATE_MAKE_TOUCH   3U
#define APPLE_TRACKPAD_MTP_STATE_TOUCHING     4U
#define APPLE_TRACKPAD_MTP_STATE_OUT_OF_RANGE 7U
#define APPLE_TRACKPAD_MTP_PALM_CLASS_MIN     6U
#define APPLE_TRACKPAD_MTP_HAND_CLASS_MAX     8U
#define APPLE_TRACKPAD_MTP_HAND_CLASS_ALT     12U
#define APPLE_TRACKPAD_PALM_MAX_INITIAL_SLOTS 3U
#define APPLE_TRACKPAD_MAX_HARDWARE_CONTACTS  16U
#define APPLE_TRACKPAD_FALLBACK_WIDTH_001MM   13000U
#define APPLE_TRACKPAD_FALLBACK_HEIGHT_001MM  8100U
#define APPLE_TRACKPAD_FALLBACK_RAW_MIN_X     (-5900)
#define APPLE_TRACKPAD_FALLBACK_RAW_MAX_X     6500
#define APPLE_TRACKPAD_FALLBACK_RAW_MIN_Y     (-200)
#define APPLE_TRACKPAD_FALLBACK_RAW_MAX_Y     7400
#define APPLE_TRACKPAD_LOGICAL_MAX            32767U

typedef struct _APPLE_TRACKPAD_POINT {
    int16_t X;
    int16_t Y;
    uint16_t Pressure;
    uint8_t PathId;
    uint8_t HasPathId;
    uint8_t IsPalm;
} APPLE_TRACKPAD_POINT;

static uint16_t ReadU16(const uint8_t *Data)
{
    return (uint16_t)((uint16_t)Data[0] | ((uint16_t)Data[1] << 8));
}

static int16_t ReadS16(const uint8_t *Data)
{
    return (int16_t)ReadU16(Data);
}

static uint32_t ReadU32(const uint8_t *Data)
{
    return (uint32_t)Data[0] | ((uint32_t)Data[1] << 8) | ((uint32_t)Data[2] << 16) |
           ((uint32_t)Data[3] << 24);
}

static void WriteU16(uint8_t *Data, uint16_t Value)
{
    Data[0] = (uint8_t)Value;
    Data[1] = (uint8_t)(Value >> 8);
}

static void WriteU32(uint8_t *Data, uint32_t Value)
{
    Data[0] = (uint8_t)Value;
    Data[1] = (uint8_t)(Value >> 8);
    Data[2] = (uint8_t)(Value >> 16);
    Data[3] = (uint8_t)(Value >> 24);
}

static int TestBit(const uint8_t Bitmap[APPLE_TRACKPAD_PALM_BITMAP_BYTES], uint8_t Bit)
{
    return (Bitmap[Bit >> 3] & (uint8_t)(1U << (Bit & 7U))) != 0U;
}

static void SetBit(uint8_t Bitmap[APPLE_TRACKPAD_PALM_BITMAP_BYTES], uint8_t Bit)
{
    Bitmap[Bit >> 3] = (uint8_t)(Bitmap[Bit >> 3] | (uint8_t)(1U << (Bit & 7U)));
}

static int IsHandClass(uint8_t ContactClass)
{
    return (ContactClass >= APPLE_TRACKPAD_MTP_PALM_CLASS_MIN &&
            ContactClass <= APPLE_TRACKPAD_MTP_HAND_CLASS_MAX) ||
           ContactClass == APPLE_TRACKPAD_MTP_HAND_CLASS_ALT;
}

static int IsInEdgeZone(const APPLE_TRACKPAD_PRECISION_STATE *State, int16_t RawX)
{
    int64_t spanX;
    int64_t margin;

    if (State->PalmEdgeZonePercent == 0U || State->RawMaxX <= State->RawMinX)
        return 0;
    spanX = (int64_t)State->RawMaxX - (int64_t)State->RawMinX;
    margin = (spanX * (int64_t)State->PalmEdgeZonePercent) / 100;
    return (int64_t)RawX < (int64_t)State->RawMinX + margin ||
           (int64_t)RawX > (int64_t)State->RawMaxX - margin;
}

static int IsDwtActive(const APPLE_TRACKPAD_PRECISION_STATE *State, uint64_t NowMs)
{
    if (!State->PalmRejectionEnabled || State->PalmTypingDelayMs == 0U || !State->HasKeyActivity ||
        NowMs < State->LastKeyActivityMs)
        return 0;
    return (NowMs - State->LastKeyActivityMs) < (uint64_t)State->PalmTypingDelayMs;
}

static uint16_t ScaleCoordinate(int16_t Value, int Minimum, int Maximum, int Invert)
{
    int32_t value = Value;
    int32_t scaled;

    if (value < Minimum)
        value = Minimum;
    if (value > Maximum)
        value = Maximum;
    if (Invert)
        value = Maximum - value;
    else
        value -= Minimum;
    scaled = value * (int32_t)APPLE_TRACKPAD_LOGICAL_MAX / (Maximum - Minimum);
    return (uint16_t)scaled;
}

/* Rectangular Kuhn-Munkres assignment for frames without stable path IDs. */
static void AssignExistingSlots(APPLE_TRACKPAD_PRECISION_STATE *State,
                                const APPLE_TRACKPAD_POINT *Points, size_t PointCount,
                                uint8_t PointUsed[APPLE_TRACKPAD_MAX_HARDWARE_CONTACTS],
                                uint8_t SlotAssigned[APPLE_TRACKPAD_PRECISION_MAX_CONTACTS])
{
    size_t activeSlots[APPLE_TRACKPAD_PRECISION_MAX_CONTACTS];
    size_t activeCount = 0;
    size_t rows;
    size_t columns;
    int rowsAreSlots;
    int64_t rowPotential[APPLE_TRACKPAD_PRECISION_MAX_CONTACTS + 1U] = {0};
    int64_t columnPotential[APPLE_TRACKPAD_MAX_HARDWARE_CONTACTS + 1U] = {0};
    size_t matchedRow[APPLE_TRACKPAD_MAX_HARDWARE_CONTACTS + 1U] = {0};
    size_t previousColumn[APPLE_TRACKPAD_MAX_HARDWARE_CONTACTS + 1U] = {0};
    size_t slot;
    size_t row;

    for (slot = 0; slot < APPLE_TRACKPAD_PRECISION_MAX_CONTACTS; slot++) {
        if (State->Slots[slot].Active)
            activeSlots[activeCount++] = slot;
    }
    if (activeCount == 0U || PointCount == 0U)
        return;

    rowsAreSlots = activeCount <= PointCount;
    rows = rowsAreSlots ? activeCount : PointCount;
    columns = rowsAreSlots ? PointCount : activeCount;

    for (row = 1U; row <= rows; row++) {
        int64_t minimum[APPLE_TRACKPAD_MAX_HARDWARE_CONTACTS + 1U];
        uint8_t used[APPLE_TRACKPAD_MAX_HARDWARE_CONTACTS + 1U] = {0};
        size_t column = 0U;
        size_t nextColumn;

        for (nextColumn = 1U; nextColumn <= columns; nextColumn++)
            minimum[nextColumn] = INT64_MAX;
        matchedRow[0] = row;
        do {
            size_t currentRow = matchedRow[column];
            int64_t delta = INT64_MAX;

            used[column] = 1U;
            nextColumn = 0U;
            for (slot = 1U; slot <= columns; slot++) {
                size_t activeIndex;
                size_t pointIndex;
                int64_t dx;
                int64_t dy;
                int64_t reducedCost;

                if (used[slot])
                    continue;
                if (rowsAreSlots) {
                    activeIndex = activeSlots[currentRow - 1U];
                    pointIndex = slot - 1U;
                } else {
                    activeIndex = activeSlots[slot - 1U];
                    pointIndex = currentRow - 1U;
                }
                dx = (int64_t)State->Slots[activeIndex].RawX - Points[pointIndex].X;
                dy = (int64_t)State->Slots[activeIndex].RawY - Points[pointIndex].Y;
                reducedCost = dx * dx + dy * dy - rowPotential[currentRow] - columnPotential[slot];
                if (reducedCost < minimum[slot]) {
                    minimum[slot] = reducedCost;
                    previousColumn[slot] = column;
                }
                if (minimum[slot] < delta) {
                    delta = minimum[slot];
                    nextColumn = slot;
                }
            }
            for (slot = 0U; slot <= columns; slot++) {
                if (used[slot]) {
                    rowPotential[matchedRow[slot]] += delta;
                    columnPotential[slot] -= delta;
                } else if (slot != 0U) {
                    minimum[slot] -= delta;
                }
            }
            column = nextColumn;
        } while (matchedRow[column] != 0U);

        do {
            nextColumn = previousColumn[column];
            matchedRow[column] = matchedRow[nextColumn];
            column = nextColumn;
        } while (column != 0U);
    }

    for (slot = 1U; slot <= columns; slot++) {
        size_t activeIndex;
        size_t pointIndex;

        if (matchedRow[slot] == 0U)
            continue;
        if (rowsAreSlots) {
            activeIndex = activeSlots[matchedRow[slot] - 1U];
            pointIndex = slot - 1U;
        } else {
            activeIndex = activeSlots[slot - 1U];
            pointIndex = matchedRow[slot] - 1U;
        }
        PointUsed[pointIndex] = 1U;
        SlotAssigned[activeIndex] = 1U;
        State->Slots[activeIndex].RawX = Points[pointIndex].X;
        State->Slots[activeIndex].RawY = Points[pointIndex].Y;
        if (Points[pointIndex].IsPalm)
            State->Slots[activeIndex].IsPalm = 1U;
    }
}

static void AssignExistingSlotsByPathId(APPLE_TRACKPAD_PRECISION_STATE *State,
                                        const APPLE_TRACKPAD_POINT *Points, size_t PointCount,
                                        uint8_t PointUsed[APPLE_TRACKPAD_MAX_HARDWARE_CONTACTS],
                                        uint8_t SlotAssigned[APPLE_TRACKPAD_PRECISION_MAX_CONTACTS])
{
    size_t slot;
    size_t point;

    for (slot = 0U; slot < APPLE_TRACKPAD_PRECISION_MAX_CONTACTS; slot++) {
        if (!State->Slots[slot].Active || !State->Slots[slot].HasPathId)
            continue;
        for (point = 0U; point < PointCount; point++) {
            if (PointUsed[point] || !Points[point].HasPathId)
                continue;
            if (Points[point].PathId == State->Slots[slot].PathId) {
                PointUsed[point] = 1U;
                SlotAssigned[slot] = 1U;
                State->Slots[slot].RawX = Points[point].X;
                State->Slots[slot].RawY = Points[point].Y;
                if (Points[point].IsPalm)
                    State->Slots[slot].IsPalm = 1U;
                break;
            }
        }
    }
}

void AppleTrackpadPrecisionReset(APPLE_TRACKPAD_PRECISION_STATE *State)
{
    if (State == NULL)
        return;
    memset(State, 0, sizeof(*State));
    State->SurfaceEnabled = 1U;
    State->ButtonEnabled = 1U;
    State->WidthHundredthsMm = APPLE_TRACKPAD_FALLBACK_WIDTH_001MM;
    State->HeightHundredthsMm = APPLE_TRACKPAD_FALLBACK_HEIGHT_001MM;
    State->RawMinX = APPLE_TRACKPAD_FALLBACK_RAW_MIN_X;
    State->RawMinY = APPLE_TRACKPAD_FALLBACK_RAW_MIN_Y;
    State->RawMaxX = APPLE_TRACKPAD_FALLBACK_RAW_MAX_X;
    State->RawMaxY = APPLE_TRACKPAD_FALLBACK_RAW_MAX_Y;
    State->TapToClickEnabled = 1U;
    State->TapMaxTime100us = 2200U;
    State->TapMaxDistanceRaw = 250U;
    State->PalmRejectionEnabled = 1U;
    State->PalmClassToolMajor = APPLE_TRACKPAD_PALM_CLASS_TOOL_MAJOR_DEFAULT;
    State->PalmLargeToolMajor = APPLE_TRACKPAD_PALM_LARGE_TOOL_MAJOR_DEFAULT;
    State->PalmTouchMajor = APPLE_TRACKPAD_PALM_TOUCH_MAJOR_DEFAULT;
    State->PalmTypingDelayMs = APPLE_TRACKPAD_PALM_TYPING_DELAY_MS_DEFAULT;
    State->PalmEdgeZonePercent = APPLE_TRACKPAD_PALM_EDGE_ZONE_PERCENT_DEFAULT;
    State->HapticsEnabled = 0U;
    State->HapticIntensity = 50U;
    State->HapticClickLevel = 2U;
}

void AppleTrackpadPrecisionConfigureTap(APPLE_TRACKPAD_PRECISION_STATE *State, int Enabled,
                                        uint16_t MaxTime100us, uint16_t MaxDistanceRaw,
                                        int ButtonDisabled)
{
    if (State == NULL)
        return;
    State->TapToClickEnabled = Enabled != 0 ? 1U : 0U;
    State->ButtonDisabled = ButtonDisabled != 0 ? 1U : 0U;
    State->TapMaxTime100us = MaxTime100us;
    State->TapMaxDistanceRaw = MaxDistanceRaw;
    State->TapCandidate = 0U;
    State->TapPreviousContactCount = 0U;
    State->TapReleasePending = 0U;
}

void AppleTrackpadPrecisionConfigurePalm(APPLE_TRACKPAD_PRECISION_STATE *State, int Enabled,
                                         uint16_t ClassToolMajor, uint16_t LargeToolMajor,
                                         uint16_t TouchMajor, uint16_t TypingDelayMs,
                                         uint8_t EdgeZonePercent)
{
    if (State == NULL)
        return;
    State->PalmRejectionEnabled = Enabled != 0 ? 1U : 0U;
    State->PalmClassToolMajor = ClassToolMajor;
    State->PalmLargeToolMajor = LargeToolMajor;
    State->PalmTouchMajor = TouchMajor;
    State->PalmTypingDelayMs = TypingDelayMs;
    State->PalmEdgeZonePercent = EdgeZonePercent <= 35U ? EdgeZonePercent : 35U;
    if (!State->PalmRejectionEnabled) {
        memset(State->PalmLatchedBitmap, 0, sizeof(State->PalmLatchedBitmap));
        memset(State->PalmClassedBitmap, 0, sizeof(State->PalmClassedBitmap));
        memset(State->ConfidentSeenBitmap, 0, sizeof(State->ConfidentSeenBitmap));
    }
}

void AppleTrackpadPrecisionConfigureHaptics(APPLE_TRACKPAD_PRECISION_STATE *State, int Enabled,
                                            uint8_t Intensity, uint8_t ClickLevel)
{
    if (State == NULL)
        return;
    State->HapticsEnabled = Enabled != 0 ? 1U : 0U;
    State->HapticIntensity = Intensity <= 100U ? Intensity : 100U;
    if (ClickLevel >= 1U && ClickLevel <= 3U)
        State->HapticClickLevel = ClickLevel;
}

void AppleTrackpadPrecisionSetSelective(APPLE_TRACKPAD_PRECISION_STATE *State, int SurfaceEnabled,
                                        int ButtonEnabled)
{
    if (State == NULL)
        return;
    State->SurfaceEnabled = SurfaceEnabled != 0 ? 1U : 0U;
    State->ButtonEnabled = ButtonEnabled != 0 ? 1U : 0U;
}

void AppleTrackpadPrecisionSetHostButton(APPLE_TRACKPAD_PRECISION_STATE *State, int OverrideEnabled,
                                         int ButtonDown)
{
    if (State == NULL)
        return;
    State->HostButtonOverride = OverrideEnabled != 0 ? 1U : 0U;
    State->HostButtonDown = ButtonDown != 0 ? 1U : 0U;
}

void AppleTrackpadPrecisionNotifyKeyActivity(APPLE_TRACKPAD_PRECISION_STATE *State, uint64_t NowMs)
{
    if (State == NULL || !State->PalmRejectionEnabled)
        return;
    State->HasKeyActivity = 1U;
    State->LastKeyActivityMs = NowMs;
}

void AppleTrackpadPrecisionResetPalmState(APPLE_TRACKPAD_PRECISION_STATE *State)
{
    if (State == NULL)
        return;
    memset(State->Slots, 0, sizeof(State->Slots));
    memset(State->PalmLatchedBitmap, 0, sizeof(State->PalmLatchedBitmap));
    memset(State->PalmClassedBitmap, 0, sizeof(State->PalmClassedBitmap));
    memset(State->ConfidentSeenBitmap, 0, sizeof(State->ConfidentSeenBitmap));
    State->TapCandidate = 0U;
    State->TapPreviousContactCount = 0U;
    State->TapReleasePending = 0U;
    State->PhysicalButtonHeld = 0U;
    State->HasKeyActivity = 0U;
    State->LastKeyActivityMs = 0ULL;
}

int AppleTrackpadPrecisionTakeTapRelease(APPLE_TRACKPAD_PRECISION_STATE *State)
{
    int pending;

    if (State == NULL)
        return 0;
    pending = State->TapReleasePending != 0U;
    State->TapReleasePending = 0U;
    return pending;
}

APPLE_TRACKPAD_PRECISION_STATUS AppleTrackpadPrecisionSetDimensions(
    APPLE_TRACKPAD_PRECISION_STATE *State, const uint8_t *DimensionsReport,
    size_t DimensionsReportLength)
{
    uint32_t width;
    uint32_t height;
    int16_t minX;
    int16_t minY;
    int16_t maxX;
    int16_t maxY;

    if (State == NULL || DimensionsReport == NULL)
        return AppleTrackpadPrecisionInvalidArgument;
    if (DimensionsReportLength < 17U ||
        DimensionsReport[0] != APPLE_TRACKPAD_SENSOR_DIMENSIONS_REPORT_ID)
        return AppleTrackpadPrecisionInvalidReport;
    width = ReadU32(DimensionsReport + 1);
    height = ReadU32(DimensionsReport + 5);
    minX = ReadS16(DimensionsReport + 9);
    minY = ReadS16(DimensionsReport + 11);
    maxX = ReadS16(DimensionsReport + 13);
    maxY = ReadS16(DimensionsReport + 15);
    if (width == 0 || height == 0 || minX >= maxX || minY >= maxY ||
        width > (UINT16_MAX * 254U - 127U) / 10U || height > (UINT16_MAX * 254U - 127U) / 10U)
        return AppleTrackpadPrecisionInvalidReport;
    State->WidthHundredthsMm = width;
    State->HeightHundredthsMm = height;
    State->RawMinX = minX;
    State->RawMinY = minY;
    State->RawMaxX = maxX;
    State->RawMaxY = maxY;
    return AppleTrackpadPrecisionSuccess;
}

static APPLE_TRACKPAD_PRECISION_STATUS TranslateMtpFrame(
    APPLE_TRACKPAD_PRECISION_STATE *State, const uint8_t *Frame, size_t FrameLength,
    uint16_t ScanTime100us, uint64_t NowMs,
    uint8_t PrecisionReport[APPLE_TRACKPAD_PRECISION_REPORT_LENGTH])
{
    APPLE_TRACKPAD_POINT points[APPLE_TRACKPAD_MAX_HARDWARE_CONTACTS];
    uint8_t pointUsed[APPLE_TRACKPAD_MAX_HARDWARE_CONTACTS] = {0};
    uint8_t slotAssigned[APPLE_TRACKPAD_PRECISION_MAX_CONTACTS] = {0};
    uint8_t slotPreviousPalm[APPLE_TRACKPAD_PRECISION_MAX_CONTACTS] = {0};
    uint8_t nextPalm[APPLE_TRACKPAD_PALM_BITMAP_BYTES] = {0};
    uint8_t nextClassed[APPLE_TRACKPAD_PALM_BITMAP_BYTES] = {0};
    uint8_t nextConfident[APPLE_TRACKPAD_PALM_BITMAP_BYTES] = {0};
    uint8_t pointCount = 0U;
    uint8_t confidentCount = 0U;
    uint8_t palmOnSurfaceCount = 0U;
    uint8_t confidentActiveCount = 0U;
    uint8_t assignedSlotCount = 0U;
    uint8_t reportedCount = 0U;
    uint8_t tapTriggered = 0U;
    uint8_t hardwareCount;
    int useTouchStates;
    int dwtActive;
    int slotBecamePalm = 0;
    int16_t singleConfidentX = 0;
    int16_t singleConfidentY = 0;
    size_t availableRecords;
    size_t index;

    if (State == NULL || Frame == NULL || PrecisionReport == NULL)
        return AppleTrackpadPrecisionInvalidArgument;
    if (FrameLength < APPLE_TRACKPAD_MTP_HEADER_LENGTH)
        return AppleTrackpadPrecisionInvalidReport;

    availableRecords = (FrameLength - APPLE_TRACKPAD_MTP_HEADER_LENGTH) /
                       APPLE_TRACKPAD_FINGER_LENGTH;
    hardwareCount = Frame[APPLE_TRACKPAD_MTP_FINGER_COUNT_OFF];
    if (hardwareCount > availableRecords || hardwareCount > APPLE_TRACKPAD_MAX_HARDWARE_CONTACTS)
        return AppleTrackpadPrecisionInvalidReport;

    if (!State->MtpTouchStatesDetected) {
        for (index = 0U; index < hardwareCount; index++) {
            const uint8_t *finger =
                Frame + APPLE_TRACKPAD_MTP_FIRST_FINGER_OFF + index * APPLE_TRACKPAD_FINGER_LENGTH;
            uint8_t touchState = (uint8_t)(ReadU16(finger + APPLE_TRACKPAD_FINGER_UNKNOWN1_OFFSET) >> 8);

            if (touchState >= APPLE_TRACKPAD_MTP_STATE_START &&
                touchState <= APPLE_TRACKPAD_MTP_STATE_OUT_OF_RANGE) {
                State->MtpTouchStatesDetected = 1U;
                break;
            }
        }
    }
    useTouchStates = State->MtpTouchStatesDetected != 0U;
    dwtActive = IsDwtActive(State, NowMs);

    for (index = 0U; index < APPLE_TRACKPAD_PRECISION_MAX_CONTACTS; index++) {
        if (State->Slots[index].Active)
            slotPreviousPalm[index] = State->Slots[index].IsPalm;
    }

    for (index = 0U; index < hardwareCount; index++) {
        const uint8_t *finger =
            Frame + APPLE_TRACKPAD_MTP_FIRST_FINGER_OFF + index * APPLE_TRACKPAD_FINGER_LENGTH;
        uint16_t unknown1 = ReadU16(finger + APPLE_TRACKPAD_FINGER_UNKNOWN1_OFFSET);
        uint16_t unknown2 = ReadU16(finger + APPLE_TRACKPAD_FINGER_UNKNOWN2_OFFSET);
        uint8_t pathId = (uint8_t)(unknown1 & 0xffU);
        uint8_t touchState = (uint8_t)(unknown1 >> 8);
        uint8_t contactClass = (uint8_t)(unknown2 & 0xffU);
        int16_t rawX = ReadS16(finger + APPLE_TRACKPAD_FINGER_X_OFFSET);
        int16_t rawY = ReadS16(finger + APPLE_TRACKPAD_FINGER_Y_OFFSET);
        int16_t toolMajor = ReadS16(finger + APPLE_TRACKPAD_FINGER_TOOL_MAJOR_OFF);
        int16_t touchMajor = ReadS16(finger + APPLE_TRACKPAD_FINGER_TOUCH_MAJOR_OFF);
        int16_t touchMinor = ReadS16(finger + APPLE_TRACKPAD_FINGER_TOUCH_MINOR_OFF);
        int16_t rawPressure = ReadS16(finger + APPLE_TRACKPAD_FINGER_PRESSURE_OFFSET);
        int onSurface;
        int isPalm = 0;

        if (useTouchStates && (touchState == APPLE_TRACKPAD_MTP_STATE_NONE ||
                               touchState == APPLE_TRACKPAD_MTP_STATE_OUT_OF_RANGE))
            continue;

        if (useTouchStates) {
            onSurface = (touchState == APPLE_TRACKPAD_MTP_STATE_MAKE_TOUCH ||
                         touchState == APPLE_TRACKPAD_MTP_STATE_TOUCHING) &&
                        touchMajor > 0;
        } else {
            onSurface = touchMajor > 0;
        }

        if (State->PalmRejectionEnabled) {
            int isHandClass = IsHandClass(contactClass);
            int classMatch = isHandClass &&
                             (State->PalmClassToolMajor == 0U ||
                              (int32_t)toolMajor > (int32_t)State->PalmClassToolMajor);
            int areaTriggered = onSurface &&
                                ((State->PalmLargeToolMajor > 0U &&
                                  (int32_t)toolMajor > (int32_t)State->PalmLargeToolMajor) ||
                                 (State->PalmTouchMajor > 0U &&
                                  ((int32_t)touchMajor > (int32_t)State->PalmTouchMajor ||
                                   (int32_t)touchMinor > (int32_t)State->PalmTouchMajor)));
            int inEdgeZone = IsInEdgeZone(State, rawX);

            if (useTouchStates) {
                int wasPalm = TestBit(State->PalmLatchedBitmap, pathId);
                int wasClassed = TestBit(State->PalmClassedBitmap, pathId);
                int wasConfident = TestBit(State->ConfidentSeenBitmap, pathId);
                int classTriggered = classMatch && wasClassed;
                int typingTriggered = onSurface && dwtActive && (!wasConfident || inEdgeZone);

                if (classMatch)
                    SetBit(nextClassed, pathId);
                if (wasPalm || classTriggered || areaTriggered || typingTriggered) {
                    SetBit(nextPalm, pathId);
                    isPalm = 1;
                    if (!wasPalm) {
                        if (classTriggered)
                            State->PalmClassRejections++;
                        else if (areaTriggered)
                            State->PalmAreaRejections++;
                        else
                            State->PalmTypingRejections++;
                    }
                } else if (onSurface) {
                    SetBit(nextConfident, pathId);
                }
            } else if (onSurface) {
                if (areaTriggered) {
                    isPalm = 1;
                    State->PalmAreaRejections++;
                } else if (dwtActive && inEdgeZone) {
                    isPalm = 1;
                    State->PalmTypingRejections++;
                }
            }
        }

        if (!onSurface)
            continue;

        points[pointCount].X = rawX;
        points[pointCount].Y = rawY;
        points[pointCount].Pressure = rawPressure > 0 ? (uint16_t)rawPressure : 0U;
        points[pointCount].PathId = pathId;
        points[pointCount].HasPathId = useTouchStates ? 1U : 0U;
        points[pointCount].IsPalm = isPalm ? 1U : 0U;
        pointCount++;
        if (isPalm)
            palmOnSurfaceCount++;
        else
            confidentCount++;
    }

    if (useTouchStates) {
        memcpy(State->PalmLatchedBitmap, nextPalm, sizeof(nextPalm));
        memcpy(State->PalmClassedBitmap, nextClassed, sizeof(nextClassed));
        memcpy(State->ConfidentSeenBitmap, nextConfident, sizeof(nextConfident));
    }

    if (!State->SurfaceEnabled) {
        pointCount = 0U;
        confidentCount = 0U;
        palmOnSurfaceCount = 0U;
    }

    if (useTouchStates)
        AssignExistingSlotsByPathId(State, points, pointCount, pointUsed, slotAssigned);
    else
        AssignExistingSlots(State, points, pointCount, pointUsed, slotAssigned);

    if (!useTouchStates && dwtActive && State->PalmRejectionEnabled) {
        for (index = 0U; index < pointCount; index++) {
            if (!pointUsed[index] && !points[index].IsPalm) {
                points[index].IsPalm = 1U;
                State->PalmTypingRejections++;
                if (confidentCount > 0U)
                    confidentCount--;
                palmOnSurfaceCount++;
            }
        }
    }

    for (index = 0U; index < APPLE_TRACKPAD_PRECISION_MAX_CONTACTS; index++) {
        if (slotAssigned[index])
            assignedSlotCount++;
    }

    /* Pass 1: allocate free slots to confident (non-palm) contacts first. */
    for (index = 0U; index < pointCount; index++) {
        size_t slot;

        if (pointUsed[index] || points[index].IsPalm)
            continue;
        for (slot = 0U; slot < APPLE_TRACKPAD_PRECISION_MAX_CONTACTS; slot++) {
            if (!State->Slots[slot].Active) {
                State->Slots[slot].Active = 1;
                State->Slots[slot].RawX = points[index].X;
                State->Slots[slot].RawY = points[index].Y;
                State->Slots[slot].HasPathId = points[index].HasPathId;
                State->Slots[slot].PathId = points[index].PathId;
                State->Slots[slot].IsPalm = 0U;
                pointUsed[index] = 1U;
                slotAssigned[slot] = 1U;
                assignedSlotCount++;
                break;
            }
        }
    }

    /* Pass 2: assign free slots to brand-new palm contacts only while at
     * least two PTP slots remain open for pointing and two-finger scroll. */
    for (index = 0U; index < pointCount; index++) {
        size_t slot;

        if (pointUsed[index] || !points[index].IsPalm)
            continue;
        if (assignedSlotCount >= APPLE_TRACKPAD_PALM_MAX_INITIAL_SLOTS)
            break;
        for (slot = 0U; slot < APPLE_TRACKPAD_PRECISION_MAX_CONTACTS; slot++) {
            if (!State->Slots[slot].Active) {
                State->Slots[slot].Active = 1;
                State->Slots[slot].RawX = points[index].X;
                State->Slots[slot].RawY = points[index].Y;
                State->Slots[slot].HasPathId = points[index].HasPathId;
                State->Slots[slot].PathId = points[index].PathId;
                State->Slots[slot].IsPalm = 1U;
                pointUsed[index] = 1U;
                slotAssigned[slot] = 1U;
                assignedSlotCount++;
                break;
            }
        }
    }

    State->LastConfidentCount = 0U;
    for (index = 0U; index < APPLE_TRACKPAD_PRECISION_MAX_CONTACTS; index++) {
        if (!slotAssigned[index] || !State->SurfaceEnabled)
            continue;
        if (State->Slots[index].IsPalm) {
            if (!slotPreviousPalm[index])
                slotBecamePalm = 1;
        } else {
            size_t pIdx;
            uint16_t pressure = 0U;

            for (pIdx = 0U; pIdx < pointCount; pIdx++) {
                if ((useTouchStates && State->Slots[index].HasPathId && points[pIdx].HasPathId &&
                     points[pIdx].PathId == State->Slots[index].PathId) ||
                    (!useTouchStates && points[pIdx].X == State->Slots[index].RawX &&
                     points[pIdx].Y == State->Slots[index].RawY)) {
                    pressure = points[pIdx].Pressure;
                    break;
                }
            }
            if (State->LastConfidentCount < APPLE_TRACKPAD_PRECISION_MAX_CONTACTS) {
                uint8_t ci = State->LastConfidentCount++;

                State->LastConfidentSlots[ci] = (uint8_t)index;
                State->LastConfidentX[ci] = State->Slots[index].RawX;
                State->LastConfidentY[ci] = State->Slots[index].RawY;
                State->LastConfidentPressure[ci] = pressure;
            }
            if (confidentActiveCount == 0U) {
                singleConfidentX = State->Slots[index].RawX;
                singleConfidentY = State->Slots[index].RawY;
            }
            confidentActiveCount++;
        }
    }

    if (!State->TapToClickEnabled || State->ButtonDisabled ||
        (State->HostButtonOverride ? State->HostButtonDown != 0U
                                   : (Frame[APPLE_TRACKPAD_MTP_BUTTONS_OFF] & 1U) != 0U) ||
        dwtActive || slotBecamePalm) {
        State->TapCandidate = 0U;
    } else if (confidentActiveCount == 1U) {
        if (State->TapPreviousContactCount == 0U) {
            State->TapCandidate = 1U;
            State->TapStartScanTime100us = ScanTime100us;
            State->TapStartRawX = singleConfidentX;
            State->TapStartRawY = singleConfidentY;
        } else if (State->TapCandidate) {
            int64_t dx = (int64_t)singleConfidentX - State->TapStartRawX;
            int64_t dy = (int64_t)singleConfidentY - State->TapStartRawY;
            uint64_t distanceSquared = (uint64_t)(dx * dx) + (uint64_t)(dy * dy);
            uint64_t maximumSquared =
                (uint64_t)State->TapMaxDistanceRaw * (uint64_t)State->TapMaxDistanceRaw;
            uint16_t elapsed = (uint16_t)(ScanTime100us - State->TapStartScanTime100us);

            if (elapsed > State->TapMaxTime100us || distanceSquared > maximumSquared)
                State->TapCandidate = 0U;
        }
    } else if (confidentActiveCount == 0U) {
        uint16_t elapsed = (uint16_t)(ScanTime100us - State->TapStartScanTime100us);

        if (State->TapCandidate && State->TapPreviousContactCount == 1U &&
            elapsed <= State->TapMaxTime100us)
            tapTriggered = 1U;
        State->TapCandidate = 0U;
    } else {
        State->TapCandidate = 0U;
    }
    State->TapPreviousContactCount = confidentActiveCount;

    memset(PrecisionReport, 0, APPLE_TRACKPAD_PRECISION_REPORT_LENGTH);
    PrecisionReport[0] = APPLE_TRACKPAD_PRECISION_REPORT_ID;
    for (index = 0U; index < APPLE_TRACKPAD_PRECISION_MAX_CONTACTS; index++) {
        APPLE_TRACKPAD_PRECISION_SLOT *slot = &State->Slots[index];
        uint8_t *contact = PrecisionReport + 1U + index * APPLE_TRACKPAD_PRECISION_CONTACT_LENGTH;

        if (!slot->Active)
            continue;
        if (slotAssigned[index] && State->SurfaceEnabled)
            contact[0] |= slot->IsPalm ? 0x02U : 0x03U;
        WriteU32(contact + 1U, (uint32_t)index);
        WriteU16(contact + 5U, ScaleCoordinate(slot->RawX, State->RawMinX, State->RawMaxX, 0));
        WriteU16(contact + 7U, ScaleCoordinate(slot->RawY, State->RawMinY, State->RawMaxY, 1));
        reportedCount++;
    }
    WriteU16(PrecisionReport + 46U, ScanTime100us);
    PrecisionReport[48] = reportedCount;

    {
        uint8_t rawButton = Frame[APPLE_TRACKPAD_MTP_BUTTONS_OFF] & 1U;
        int palmOnlyClick =
            State->PalmRejectionEnabled && palmOnSurfaceCount > 0U && confidentCount == 0U;

        if (rawButton != 0U) {
            if (!State->PhysicalButtonHeld) {
                if (palmOnlyClick)
                    State->PalmClicksSuppressed++;
                else
                    State->PhysicalButtonHeld = 1U;
            }
        } else {
            State->PhysicalButtonHeld = 0U;
        }
    }

    if (State->HostButtonOverride) {
        if (State->ButtonEnabled && !State->ButtonDisabled)
            PrecisionReport[49] = State->HostButtonDown ? 1U : 0U;
    } else if (State->ButtonEnabled && !State->ButtonDisabled) {
        PrecisionReport[49] = State->PhysicalButtonHeld;
    }
    if (tapTriggered && State->ButtonEnabled && !State->ButtonDisabled) {
        PrecisionReport[49] = 1U;
        State->TapReleasePending = 1U;
    }

    for (index = 0U; index < APPLE_TRACKPAD_PRECISION_MAX_CONTACTS; index++) {
        if (State->Slots[index].Active && !slotAssigned[index])
            memset(&State->Slots[index], 0, sizeof(State->Slots[index]));
    }
    return AppleTrackpadPrecisionSuccess;
}

APPLE_TRACKPAD_PRECISION_STATUS AppleTrackpadPrecisionTranslateMtpAtTime(
    APPLE_TRACKPAD_PRECISION_STATE *State, const uint8_t *AppleReport, size_t AppleReportLength,
    uint16_t ScanTime100us, uint64_t NowMs,
    uint8_t PrecisionReport[APPLE_TRACKPAD_PRECISION_REPORT_LENGTH])
{
    const uint8_t *frame = AppleReport;
    size_t frameLength = AppleReportLength;

    if (State == NULL || AppleReport == NULL || PrecisionReport == NULL)
        return AppleTrackpadPrecisionInvalidArgument;
    if (AppleReportLength < APPLE_TRACKPAD_MTP_HEADER_LENGTH ||
        AppleReport[0] != APPLE_TRACKPAD_MTP_REPORT_ID)
        return AppleTrackpadPrecisionInvalidReport;

    /* Aura's MTP 0x75 frame has report ID 0x75 at byte 0 inside the 38-byte header
     * (byte 22 = finger count, byte 23 = button, byte 38 = first 30-byte record),
     * matching input_tp.c (TP_HDR_LEN=38, TP_HDR_COUNT=22, TP_HDR_BUTTON=23). */
    return TranslateMtpFrame(State, frame, frameLength, ScanTime100us, NowMs, PrecisionReport);
}
