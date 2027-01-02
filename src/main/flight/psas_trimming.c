/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include "platform.h"

#if ENABLE_PSAS

#include <math.h>
#include <string.h>

#include "common/maths.h"

#include "fc/rc.h"

#include "flight/psas_trimming.h"
#include "flight/pid.h"

// Timeout for a quick ADJUSTMENT exit/re-entry to cycle to the next enabled axis
#define TRIMMING_AXIS_CYCLE_TIMEOUT_US 1500000U  // 1.5 s

STATIC_UNIT_TESTED psas_trimming_data_t psasTrimmingData;
// The last RC switch position from rc_adjustments
STATIC_UNIT_TESTED uint8_t psasTrimmingRequestedState = TRIMMING_OFF;

static void estimateActiveTrimAxis(void);

void psasTrimmingInit(const psasProfile_t *psasProfile)
{
    const uint8_t prevEnabledMask = psasTrimmingData.enabledMask;

    psasTrimmingData.deadband = psasProfile->psas_trim_deadband * 0.1f;
    psasTrimmingData.rate = psasProfile->psas_trim_rate * 0.01f;
    psasTrimmingData.outputRange = psasProfile->psas_trim_limit;
    psasTrimmingData.tauReset = psasProfile->psas_trim_tau_reset * 0.001f;
    psasTrimmingData.enabledMask = psasProfile->psas_trim_enabled_mask;
    psasTrimmingData.entryMode = psasProfile->psas_trim_entry_mode;

    if (psasTrimmingData.enabledMask == 0) {
        psasTrimmingData.state = TRIMMING_OFF;
    } else if (prevEnabledMask == 0) {
        setPsasTrimmingState(psasTrimmingRequestedState);
    } else if (psasTrimmingData.state == TRIMMING_ADJUSTMENT
           && !isPsasTrimmingChannelEnabled(psasTrimmingData.activeAxis)) {
        // The active axis was disabled by a profile change. Re-pick among the
        // still-enabled axes so the switch position (ADJUSTMENT) keeps working
        // without requiring the pilot to toggle it.
        estimateActiveTrimAxis();
    }

    for (uint8_t axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        pt1FilterUpdateCutoff(&psasTrimmingData.stickLowpass[axis], pt1FilterGainFromDelay(psasProfile->psas_trim_lowpass_time * 0.001f, pidRuntime.dT));
        if (isPsasTrimmingChannelEnabled(axis)) {
            psasTrimmingData.neutralPos[axis] = constrainf(psasProfile->psas_trim_neutral[axis], -psasTrimmingData.outputRange, psasTrimmingData.outputRange);
            if (psasTrimmingData.state == TRIMMING_OFF || ((prevEnabledMask & (1 << axis)) == 0)) {
                psasTrimmingData.output[axis] = psasTrimmingData.neutralPos[axis];
            } else {
                // Keep a held trim, but inside the current limit
                psasTrimmingData.output[axis] = constrainf(psasTrimmingData.output[axis], -psasTrimmingData.outputRange, psasTrimmingData.outputRange);
            }
        } else {
            psasTrimmingData.neutralPos[axis] = 0.0f;
            psasTrimmingData.output[axis] = 0.0f;
        }
    }
    psasTrimmingResetStickFilters();
}

// Apply trim to bigger stick deflection
static void estimateActiveTrimAxis(void)
{
        float maxStick = -1.0f;
        for (uint8_t axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
            if (!isPsasTrimmingChannelEnabled(axis)) {
                continue;
            }
            const float absStick = fabsf(getRcDeflection(axis) * 100.0f);
            if (absStick > maxStick) {
                maxStick = absStick;
                psasTrimmingData.activeAxis = axis;
            }
        }
}

static void advanceToNextEnabledAxis(uint8_t currentAxis)
{
    for (uint8_t offset = 1; offset < XYZ_AXIS_COUNT; offset++) {
        const uint8_t candidate = (currentAxis + offset) % XYZ_AXIS_COUNT;
        if (isPsasTrimmingChannelEnabled(candidate)) {
            psasTrimmingData.activeAxis = candidate;
            return;
        }
    }
    // No other enabled axis: leave activeAxis unchanged
}

void setPsasTrimmingState(uint8_t state)
{
    psasTrimmingRequestedState = state;
    if (psasTrimmingData.enabledMask == 0) {
        return;
     }

    const uint8_t prevState = psasTrimmingData.state;

    if (prevState == TRIMMING_ADJUSTMENT && state != TRIMMING_ADJUSTMENT) {
        psasTrimmingData.lastAdjustExitTimeUs = micros();
        psasTrimmingData.hasLastAdjustExit = true;
    }

    psasTrimmingData.state = state;

    if (state != TRIMMING_ADJUSTMENT) {
        return;
    }

    // Entering ADJUSTMENT from OFF or FIX.
    //  Quick re-entry after the previous exit cycles to the next enabled axis;
    // a slower one picks by stick deflection as before.
    if (psasTrimmingData.hasLastAdjustExit
        && (uint32_t)(micros() - psasTrimmingData.lastAdjustExitTimeUs) < TRIMMING_AXIS_CYCLE_TIMEOUT_US) {
        advanceToNextEnabledAxis(psasTrimmingData.activeAxis);
    } else {
        estimateActiveTrimAxis();
    }
    psasTrimmingData.hasLastAdjustExit = false;
}

static inline float deadBand(float value, float zone)
{
    if (fabsf(value) < zone) {
        return 0.0f;
    }
    return value > 0.0f ? value - zone : value + zone;
}

void psasTrimmingUpdate(void)
{
    if (psasTrimmingData.enabledMask == 0) {
        return;
    }
    for (uint8_t axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        psasTrimmingData.stickFiltered[axis] = pt1FilterApply(&psasTrimmingData.stickLowpass[axis], getRcDeflection(axis) * 100.0f);
    }

    if (psasTrimmingData.state == TRIMMING_FIX) {
        return;
    } else if (psasTrimmingData.state == TRIMMING_OFF) {
        for (uint8_t axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
            psasTrimmingData.output[axis] += -(psasTrimmingData.output[axis] - psasTrimmingData.neutralPos[axis]) / psasTrimmingData.tauReset * pidRuntime.dT;
        }
    } else if (psasTrimmingData.state == TRIMMING_ADJUSTMENT) {
        const uint8_t activeAxis = psasTrimmingData.activeAxis;
        const float stickFiltered = psasTrimmingData.stickFiltered[activeAxis];
        psasTrimmingData.output[activeAxis] += deadBand(stickFiltered, psasTrimmingData.deadband) * psasTrimmingData.rate * pidRuntime.dT;
        psasTrimmingData.output[activeAxis] = constrainf(psasTrimmingData.output[activeAxis], -psasTrimmingData.outputRange, psasTrimmingData.outputRange);
    }
}

float getPsasTrimmingOutput(uint8_t axis)
{
    return psasTrimmingData.output[axis];
}

bool isPsasTrimmingChannelEnabled(uint8_t axis)
{
    return (psasTrimmingData.enabledMask & (1 << axis)) != 0;
}

uint8_t getPsasTrimmingState(void)
{
    return psasTrimmingData.state;
}

uint8_t getPsasTrimmingActiveChannel(void)
{
    return psasTrimmingData.activeAxis;
}

void psasTrimmingClearOutputIfOff(void)
{
    if (psasTrimmingData.state == TRIMMING_OFF) {
        for (uint8_t axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
            psasTrimmingData.output[axis] = psasTrimmingData.neutralPos[axis];
        }
    }
}

void psasTrimmingResetStickFilters(void)
{
    for (uint8_t axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        psasTrimmingData.stickLowpass[axis].state = 0.0f;
        psasTrimmingData.stickFiltered[axis] = 0.0f;
    }
}

// Apply the captured PID sums as initial trimmer offsets on PSAS entry,
// to make the transition from Acro bumpless. Skipped when:
//  - trimming is globally disabled (enabledMask == 0);
//  - trimming on this axis is disabled;
//  - the PID sum on this axis is zero (nothing to compensate, keep any
//    configured profile neutral);
//  - the stick is deflected on this axis (pilot is maneuvering, not
//    trimming). With stick centered, PSAS base output is near zero, so
//    trim = PID sum matches the PID output that was driving the servo
//    before the switch.
void psasTrimmingApplyEntryOffset(const float offsets[XYZ_AXIS_COUNT],
                                  const float pidPassDeflection[XYZ_AXIS_COUNT])
{
    if (psasTrimmingData.enabledMask == 0 ||
        psasTrimmingData.entryMode == PSAS_TRIM_ENTRY_OFF) {
        return;
    }
    for (uint8_t axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        if (!isPsasTrimmingChannelEnabled(axis)) {
            continue;
        }
        if (offsets[axis] == 0.0f) {
            continue;
        }
        // Gate on the deflection that produced the captured PID sum, not the
        // current stick: an RC update between the PID pass and PSAS entry can
        // release the stick and let a maneuver through if we read it now.
        if (pidPassDeflection[axis] >= psasTrimmingData.deadband) {
            continue;
        }
        psasTrimmingData.output[axis] = constrainf(offsets[axis],
            -psasTrimmingData.outputRange, psasTrimmingData.outputRange);
    }
}

psasTrimEntryMode_e getPsasTrimmingEntryMode(void)
{
    return psasTrimmingData.entryMode;
}

uint8_t getPsasTrimmingRequestedState(void)
{
    return psasTrimmingRequestedState;
}

#endif // ENABLE_PSAS
