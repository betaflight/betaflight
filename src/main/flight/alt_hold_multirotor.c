/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Betaflight. If not, see <http://www.gnu.org/licenses/>.
 */

#include "platform.h"

#ifndef USE_WING

#include "math.h"

#ifdef USE_ALTITUDE_HOLD

#include "build/debug.h"
#include "common/maths.h"
#include "config/config.h"

#include "fc/rc.h"
#include "fc/runtime_config.h"

#include "flight/autopilot.h"
#include "flight/failsafe.h"
#include "flight/flight_plan_nav.h"
#include "flight/position.h"
#include "flight/position_estimator.h"
#include "flight/position_nav.h"
#include "flight/pos_hold.h"

#include "rx/rx.h"
#include "pg/autopilot.h"
#include "scheduler/scheduler.h"

#include "alt_hold.h"

// TASK_ALTHOLD is event driven off positionEstimatorUpdate(), so it runs as soon
// as a new altitude estimate exists rather than at an arbitrary phase relative to
// it. If the estimator is not running at all (TASK_POSITION disabled) this is the
// interval after which the task falls back to periodic scheduling, so that mode
// entry and exit are still serviced.
#define ALTHOLD_FALLBACK_PERIOD_US (2 * TASK_PERIOD_HZ(ALTHOLD_TASK_RATE_HZ))

typedef struct {
    bool isActive;
    float targetAltitudeCm;
    float maxClimbRate;
    float targetVelocity;
    float deadband;
    bool allowStickAdjustment;
    float emergencyDescentRateCmS;  // > 0 while an emergency descent has been commanded
} altHoldState_t;

altHoldState_t altHold;

// The configured rate a climb or descent runs at when it does not state its own (cm/s).
float altHoldGetClimbRateCmS(void)
{
    return altHoldConfig()->climbRate * 10.0f;
}

// Pushed by whoever owns the descent (an emergency rescue descent with no usable XY estimate).
// Alt hold flies it as a landing; the caller owns the rate and when it stops.
void altHoldSetEmergencyDescent(bool active, float rateCmS)
{
    altHold.emergencyDescentRateCmS = active ? rateCmS : 0.0f;
}

static void altHoldReset(void)
{
    resetAltitudeControl();
    altHold.targetAltitudeCm = getAltitudeCmControl();
    altHold.targetVelocity = 0.0f;
}

void altHoldInit(void)
{
    altHold.isActive = false;
    altHold.deadband = altHoldConfig()->deadband / 100.0f;
    altHold.allowStickAdjustment = altHoldConfig()->deadband;
    altHold.maxClimbRate = altHoldConfig()->climbRate * 10.0f; // 50 in CLI means 500cm/s
    altHoldReset();
}

static void altHoldProcessTransitions(void) {

    if (FLIGHT_MODE(ALT_HOLD_MODE)) {
        if (!altHold.isActive) {
            altHoldReset();
            autopilotCaptureHoverThrottleForAltHold();
            altHold.isActive = true;
        }
    } else {
        if (altHold.isActive) {
            // The mixer uses this throttle in GPS rescue until the rescue task runs.
            // Do not set it to zero when GPS rescue takes control from altitude hold.
            if (!FLIGHT_MODE(GPS_RESCUE_MODE)) {
                resetAltitudeControl();
            }
            autopilotClearAltHoldHoverThrottle();
        }
        altHold.isActive = false;
    }
}

static void altHoldUpdateTargetAltitude(timeUs_t taskIntervalUs)
{
    // User can adjust the target altitude with throttle, but only when
    // - throttle is outside deadband, and
    // - throttle is not low (zero), and
    // - deadband is not configured to zero

    float stickFactor = 0.0f;

    if (altHold.allowStickAdjustment && !failsafeIsActive() && calculateThrottleStatus() != THROTTLE_LOW) {
        const float rcThrottle = rcCommand[THROTTLE];
        const float hoverThrottle = rcUsToThrottle(autopilotGetEffectiveHoverThrottlePwm());
        const float lowThreshold = hoverThrottle - altHold.deadband * hoverThrottle;
        const float highThreshold = hoverThrottle + altHold.deadband * (1.0f - hoverThrottle);

        if (rcThrottle < lowThreshold) {
            stickFactor = scaleRangef(rcThrottle, 0.0f, lowThreshold, -1.0f, 0.0f);
        } else if (rcThrottle > highThreshold) {
            stickFactor = scaleRangef(rcThrottle, highThreshold, 1.0f, 0.0f, 1.0f);
        }
    }
    // StickFactor is a multiplier for maxClimbRate, based on throttle position, that sets the ascend or descend velocity
    // is zero at zero throttle and within the deadband, meaning no requested change in altitude
    // below the lower deadband limit, it is negative, changing from 0 to -1, or full descend speed, reached just above zero throttle
    // conversely, as throttle moves above the upper deadband limit, StickFactor increased from 0 to 1 at full throttle
    // when throttle is moved quickly upwards from being fully down, it passes through the maximum descent rate range, leading to a negative glitch.
    // a similar downgoing glitch occurs when exiting upwards from zero throttle
    // these glitches are minimised  when these transitions are quick

    const float maxClimbRate = altHold.maxClimbRate;
    altHold.targetVelocity = stickFactor * maxClimbRate;
    // prevent pilot altitude adjustments from moving the target altitude so far away from current altitude
    // that it might be difficult to get back to a similar target altitude in a reasonable time.
    // the altitude target cannot be moved to a location that cannot be reached in 1s at maxClimbRate
    // this constrains the P and I response to user target changes, but not D of F responses
    if (fabsf(getAltitudeCmControl() - altHold.targetAltitudeCm) < maxClimbRate * 1.0f /* s */) {
        altHold.targetAltitudeCm += altHold.targetVelocity * US_TO_INTERVAL(taskIntervalUs);
    }
}

// The landing alt hold is flying, if any: a flight plan landing, a commanded emergency
// descent, or a failsafe landing.
static bool altHoldLandingProfile(landingProfile_t *profile)
{
    float touchdownRateCmS = 0.0f;
    float maxRateCmS = 0.0f;
    if (flightPlanNavIsLanding()) {
        touchdownRateCmS = maxRateCmS = flightPlanNavGetLandingRateCmS();
    } else if (altHold.emergencyDescentRateCmS > 0.0f) {
        touchdownRateCmS = maxRateCmS = altHold.emergencyDescentRateCmS;
    } else if (failsafePhase() == FAILSAFE_LANDING) {
        touchdownRateCmS = autopilotConfig()->landingDescentRate;
        maxRateCmS = MAX(altHold.maxClimbRate, touchdownRateCmS);
    }
    profile->touchdownRateCmS = touchdownRateCmS;
    profile->maxRateCmS = maxRateCmS;
    return touchdownRateCmS > 0.0f;
}

static bool navLegOwnsAltitude(void)
{
#ifdef USE_POSITION_HOLD
    // The leg's altitude ramp only moves while the position controller runs.
    if (!isAutopilotInControl()) {
        return false;
    }
#endif
    return positionNavHasActiveTarget() && positionNavGetActiveCommand()->includeAltitude;
}

static void altHoldUpdate(timeUs_t taskIntervalUs)
{
    landingProfile_t profile;
    if (altHoldLandingProfile(&profile)) {
        autopilotLand(&profile, altHold.targetAltitudeCm, taskIntervalUs);
        altHold.targetAltitudeCm = autopilotLandingTargetAltitudeCm();
        altHold.targetVelocity = 0.0f;
        return;
    }

    if (altHoldConfig()->climbRate) {
        altHoldUpdateTargetAltitude(taskIntervalUs); // check if the pilot has changed the target altitude using sticks
    }

    float targetAltitudeCm = altHold.targetAltitudeCm;
    float targetAltitudeVelocity = altHold.targetVelocity;
    float velLimitCmS = altHold.maxClimbRate;

    // A nav leg owns the vertical channel while one is flying. It states the altitude it is
    // commanding right now (already ramped at the leg's rate), the rate that goes with it, and the
    // cap on that rate. Nothing here re-derives any of it, or asks what the leg is for.
    if (navLegOwnsAltitude()) {
        targetAltitudeCm = positionNavGetTargetAltitudeCm();
        targetAltitudeVelocity = positionNavGetTargetVelocityCmS().z;
        velLimitCmS = positionNavGetVerticalRateLimitCmS();
        // track it, so alt hold does not revert to a pre-nav target altitude when the leg ends
        altHold.targetAltitudeCm = targetAltitudeCm;
    }

    altitudeControl(targetAltitudeCm, taskIntervalUs, targetAltitudeVelocity, velLimitCmS);
}

bool altHoldUpdateCheck(timeUs_t currentTimeUs, timeDelta_t currentDeltaTimeUs)
{
    UNUSED(currentTimeUs);

    if (positionEstimatorTakeUpdate(POS_EST_CONSUMER_ALTHOLD)) {
        return true;
    }

    // No estimator running, so fall back to periodic scheduling
    return currentDeltaTimeUs >= ALTHOLD_FALLBACK_PERIOD_US;
}

void updateAltHold(timeUs_t currentTimeUs) {
    UNUSED(currentTimeUs);

    // check for enabling Alt Hold, otherwise do as little as possible while inactive
    altHoldProcessTransitions();

    if (altHold.isActive) {
        // Event driven, so the interval between runs is the estimator's, not the nominal task period
        altHoldUpdate(autopilotTaskIntervalUs(TASK_PERIOD_HZ(ALTHOLD_TASK_RATE_HZ)));
    }
}

bool isAltHoldActive(void) {
    return altHold.isActive;
}

#endif // USE_ALTITUDE_HOLD
#endif // !USE_WING
