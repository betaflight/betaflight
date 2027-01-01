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

#include <stdint.h>
#include <stdbool.h>
#include <limits.h>
#include <string.h>

extern "C" {

    #include "platform.h"
    #include "build/debug.h"
    #include "pg/pg_ids.h"

    #include "common/filter.h"
    #include "common/vector.h"

    #include "fc/core.h"
    #include "fc/rc_controls.h"
    #include "fc/runtime_config.h"

    #include "flight/alt_hold.h"
    #include "flight/autopilot_multirotor.h"
    #include "flight/failsafe.h"
    #include "flight/imu.h"
    #include "flight/pid.h"
    #include "flight/position.h"
    #include "flight/position_estimator.h"
    #include "flight/position_nav.h"

    #include "io/gps.h"

    #include "rx/rx.h"
    #include "scheduler/scheduler.h"

    #include "pg/alt_hold.h"
    #include "pg/autopilot.h"

    #include "sensors/acceleration.h"
    #include "sensors/gyro.h"

    PG_REGISTER(accelerometerConfig_t, accelerometerConfig, PG_ACCELEROMETER_CONFIG, 0);
    PG_REGISTER(altHoldConfig_t, altHoldConfig, PG_ALTHOLD_CONFIG, 0);
    PG_REGISTER(autopilotConfig_t, autopilotConfig, PG_AUTOPILOT, 0);
    PG_REGISTER(gyroConfig_t, gyroConfig, PG_GYRO_CONFIG, 0);
    PG_REGISTER(positionConfig_t, positionConfig, PG_POSITION, 0);
    PG_REGISTER(rcControlsConfig_t, rcControlsConfig, PG_RC_CONTROLS_CONFIG, 0);

    failsafePhase_e testFailsafePhase = FAILSAFE_IDLE;
    bool failsafeIsActive(void) { return testFailsafePhase != FAILSAFE_IDLE; }
    failsafePhase_e failsafePhase(void) { return testFailsafePhase; }
    bool testNavLanding = false;
    float testNavLandingRateCmS = 0.0f;
    bool flightPlanNavIsLanding(void) { return testNavLanding; }
    float flightPlanNavGetLandingRateCmS(void) { return testNavLandingRateCmS; }
    timeUs_t testMicrosUs = 0;
    timeUs_t micros(void) { return testMicrosUs; }
    timeUs_t currentTimeUs = 0;
    bool isAltHoldActive();
    extern float testAltitudeCm;
    extern float testAltitudeDerivativeCmS;
    extern float testAltitudeAccelerationCmS;
    extern float testCosTiltAngle;
    extern throttleStatus_e testThrottleStatus;
    extern bool testEstimatorUpdatePending;
    extern timeDelta_t testTaskDeltaTimeUs;
    extern bool testNavActive;
    extern bool testNavReached;
    extern positionNavCommand_t testNavCommand;
    extern vector3_t testNavTargetVelCmS;
    extern float testNavTargetAltCm;
    extern float testNavRateLimitCmS;
    extern bool testAutopilotInControl;
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

uint32_t millisRW;
uint32_t millis() {
    return millisRW;
}

class AltholdControlUnittest : public ::testing::Test {
protected:
    void SetUp() override {
        memset(&attitude, 0, sizeof(attitude));
        memset(&gpsSol, 0, sizeof(gpsSol));
        memset(rcCommand, 0, sizeof(rcCommand));
        flightModeFlags = 0;
        millisRW = 0;
        testAltitudeCm = 0.0f;
        testAltitudeDerivativeCmS = 0.0f;
        testAltitudeAccelerationCmS = 0.0f;
        testCosTiltAngle = 1.0f;
        testThrottleStatus = THROTTLE_LOW;
        testEstimatorUpdatePending = false;
        testTaskDeltaTimeUs = TASK_PERIOD_HZ(ALTHOLD_TASK_RATE_HZ);
        testNavActive = false;
        testNavReached = false;
        memset(&testNavCommand, 0, sizeof(testNavCommand));
        testNavTargetVelCmS = (vector3_t){{0, 0, 0}};
        testNavTargetAltCm = 0.0f;
        testNavRateLimitCmS = 0.0f;
        testAutopilotInControl = true;
        testFailsafePhase = FAILSAFE_IDLE;
        testNavLanding = false;
        testNavLandingRateCmS = 0.0f;
        testMicrosUs += 1000000;
        altHoldSetEmergencyDescent(false, 0.0f);

        autopilotConfig_t *apCfg = autopilotConfigMutable();
        apCfg->hoverThrottle = 1500;
        apCfg->throttleMin = 1000;
        apCfg->throttleMax = 2000;
        apCfg->altitudeP = 50;
        apCfg->altitudeI = 50;
        apCfg->altitudeD = 50;
        apCfg->altitudeA = 50;
        apCfg->altitudeF = 0;
        apCfg->landingAltitudeM = 5;
        apCfg->landingDescentRate = 50;

        altHoldConfig_t *ahCfg = altHoldConfigMutable();
        ahCfg->deadband = 10;
        ahCfg->climbRate = 50;

        rxConfigMutable()->mincheck = 1050;

        autopilotInit();
        altHoldInit();
        resetAltitudeControl();
    }
};

TEST(AltholdUnittest, altHoldTransitionsTest)
{
    updateAltHold(currentTimeUs);
    EXPECT_EQ(isAltHoldActive(), false);

    flightModeFlags |= ALT_HOLD_MODE;
    millisRW = 42;
    updateAltHold(currentTimeUs);
    EXPECT_EQ(isAltHoldActive(), true);

    flightModeFlags ^= ALT_HOLD_MODE;
    millisRW = 56;
    updateAltHold(currentTimeUs);
    EXPECT_EQ(isAltHoldActive(), false);

    flightModeFlags |= ALT_HOLD_MODE;
    millisRW = 64;
    updateAltHold(currentTimeUs);
    EXPECT_EQ(isAltHoldActive(), true);
}

TEST(AltholdUnittest, altHoldTransitionsTestUnfinishedExitEnter)
{
    altHoldInit();
    EXPECT_EQ(isAltHoldActive(), false);

    flightModeFlags |= ALT_HOLD_MODE;
    millisRW = 42;
    updateAltHold(currentTimeUs);
    EXPECT_EQ(isAltHoldActive(), true);
}

TEST(AltholdUnittest, altHoldCapturesHoverThrottleWhenConfigZero)
{
    altHoldInit();
    autopilotConfigMutable()->hoverThrottle = 0;
    rcCommand[THROTTLE] = rcUsToThrottle(1450);

    flightModeFlags |= ALT_HOLD_MODE;
    updateAltHold(currentTimeUs);
    EXPECT_EQ(autopilotGetEffectiveHoverThrottlePwm(), 1450);

    flightModeFlags &= ~ALT_HOLD_MODE;
    updateAltHold(currentTimeUs);
    EXPECT_EQ(autopilotGetEffectiveHoverThrottlePwm(), AP_HOVER_THROTTLE_DEFAULT);
}

TEST(AltholdUnittest, fixedHoverThrottleIsZeroBelowLowestFixedValue)
{
    EXPECT_EQ(autopilotFixedHoverThrottle(0), 0);
    EXPECT_EQ(autopilotFixedHoverThrottle(1), 0);
    EXPECT_EQ(autopilotFixedHoverThrottle(2), 0);
    EXPECT_EQ(autopilotFixedHoverThrottle(1099), 0);
    EXPECT_EQ(autopilotFixedHoverThrottle(1100), 1100);
    EXPECT_EQ(autopilotFixedHoverThrottle(1700), 1700);
}

TEST(AltholdUnittest, effectiveHoverThrottleUsesOnlyFixedConfigValues)
{
    altHoldInit();

    // 2 is what the app's Failsafe tab stored on 2026.12.1 and 2026.12.2
    for (const uint16_t notFixed : { 0, 1, 2, 1099 }) {
        autopilotConfigMutable()->hoverThrottle = notFixed;
        EXPECT_EQ(autopilotGetEffectiveHoverThrottlePwm(), AP_HOVER_THROTTLE_DEFAULT) << "hoverThrottle " << notFixed;
    }

    for (const uint16_t fixed : { 1100, 1700 }) {
        autopilotConfigMutable()->hoverThrottle = fixed;
        EXPECT_EQ(autopilotGetEffectiveHoverThrottlePwm(), fixed) << "hoverThrottle " << fixed;
    }
}

TEST(AltholdUnittest, altHoldCapturesHoverThrottleWhenConfigNotFixed)
{
    for (const uint16_t notFixed : { 0, 1, 2, 1099 }) {
        altHoldInit();
        autopilotConfigMutable()->hoverThrottle = notFixed;
        rcCommand[THROTTLE] = rcUsToThrottle(1450);

        flightModeFlags |= ALT_HOLD_MODE;
        updateAltHold(currentTimeUs);
        EXPECT_EQ(autopilotGetEffectiveHoverThrottlePwm(), 1450) << "hoverThrottle " << notFixed;

        flightModeFlags &= ~ALT_HOLD_MODE;
        updateAltHold(currentTimeUs);
    }
}

TEST(AltholdUnittest, altHoldDoesNotCaptureHoverThrottleWhenConfigFixed)
{
    for (const uint16_t fixed : { 1100, 1700 }) {
        altHoldInit();
        autopilotConfigMutable()->hoverThrottle = fixed;
        rcCommand[THROTTLE] = rcUsToThrottle(1450);

        flightModeFlags |= ALT_HOLD_MODE;
        updateAltHold(currentTimeUs);
        EXPECT_EQ(autopilotGetEffectiveHoverThrottlePwm(), fixed) << "hoverThrottle " << fixed;

        flightModeFlags &= ~ALT_HOLD_MODE;
        updateAltHold(currentTimeUs);
    }
}

TEST_F(AltholdControlUnittest, AltitudeControlRaisesThrottleWhenBelowTarget)
{
    testAltitudeCm = 0.0f;
    testAltitudeDerivativeCmS = 0.0f;
    testAltitudeAccelerationCmS = 0.0f;
    altitudeControl(100.0f, TASK_PERIOD_HZ(100), 0.0f, 500.0f);
    const float belowTargetThrottle = getAutopilotThrottle();

    resetAltitudeControl();
    testAltitudeCm = 200.0f;
    testAltitudeDerivativeCmS = 0.0f;
    testAltitudeAccelerationCmS = 0.0f;
    altitudeControl(100.0f, TASK_PERIOD_HZ(100), 0.0f, 500.0f);
    const float aboveTargetThrottle = getAutopilotThrottle();

    EXPECT_GT(belowTargetThrottle, aboveTargetThrottle);
}

// The A term opposes measured vertical acceleration: altitudeA = -acceleration * altitudeKa,
// so climbing acceleration must take throttle off. Getting that sign wrong would turn it into
// positive feedback on vertical acceleration, and no other test would notice - every other
// case in this file holds testAltitudeAccelerationCmS at zero.
//
// Altitude and vertical velocity are held exactly at target so P, I, D and F all contribute
// nothing and the A term is the only thing that differs between the two scenarios.
TEST_F(AltholdControlUnittest, AltitudeControlLowersThrottleWhenAcceleratingUpward)
{
    testAltitudeCm = 100.0f;
    testAltitudeDerivativeCmS = 0.0f;
    testAltitudeAccelerationCmS = 0.0f;
    altitudeControl(100.0f, TASK_PERIOD_HZ(100), 0.0f, 500.0f);
    const float noAccelerationThrottle = getAutopilotThrottle();

    resetAltitudeControl();
    testAltitudeCm = 100.0f;
    testAltitudeDerivativeCmS = 0.0f;
    testAltitudeAccelerationCmS = 200.0f; // accelerating upward
    altitudeControl(100.0f, TASK_PERIOD_HZ(100), 0.0f, 500.0f);
    const float upwardAccelerationThrottle = getAutopilotThrottle();

    // altitudeKa is 50 * 0.006 = 0.3, so this is roughly 60 PWM of opposition.
    EXPECT_LT(upwardAccelerationThrottle, noAccelerationThrottle);
}

TEST_F(AltholdControlUnittest, AltitudeControlRespectsVelocityLimit)
{
    testAltitudeCm = 0.0f;
    testAltitudeDerivativeCmS = 0.0f;
    testAltitudeAccelerationCmS = 0.0f;
    altitudeControl(200.0f, TASK_PERIOD_HZ(100), 0.0f, 100.0f);
    const float limitedThrottle = getAutopilotThrottle();

    resetAltitudeControl();
    altitudeControl(800.0f, TASK_PERIOD_HZ(100), 0.0f, 1000.0f);
    const float highLimitThrottle = getAutopilotThrottle();

    EXPECT_GT(highLimitThrottle, limitedThrottle);
}

TEST_F(AltholdControlUnittest, AltitudeControlCompensatesForTilt)
{
    testAltitudeCm = 100.0f;
    testAltitudeDerivativeCmS = 0.0f;
    testAltitudeAccelerationCmS = 0.0f;
    testCosTiltAngle = 1.0f;
    altitudeControl(100.0f, TASK_PERIOD_HZ(100), 0.0f, 500.0f);
    const float levelThrottle = getAutopilotThrottle();

    resetAltitudeControl();
    testCosTiltAngle = 0.5f;
    altitudeControl(100.0f, TASK_PERIOD_HZ(100), 0.0f, 500.0f);
    const float tiltedThrottle = getAutopilotThrottle();

    EXPECT_GT(tiltedThrottle, levelThrottle);
}

// TASK_ALTHOLD is event driven off positionEstimatorUpdate() rather than run on a
// fixed period, so it starts as soon as a new altitude estimate exists.
TEST_F(AltholdControlUnittest, AltHoldIsScheduledByEstimatorUpdates)
{
    // Nothing published and no time elapsed: nothing to do
    EXPECT_FALSE(altHoldUpdateCheck(currentTimeUs, 0));

    // A new estimate schedules the task, and only once
    testEstimatorUpdatePending = true;
    EXPECT_TRUE(altHoldUpdateCheck(currentTimeUs, 0));
    EXPECT_FALSE(altHoldUpdateCheck(currentTimeUs, 0));

    // With no estimator running, periodic scheduling still services transitions
    EXPECT_FALSE(altHoldUpdateCheck(currentTimeUs, TASK_PERIOD_HZ(ALTHOLD_TASK_RATE_HZ)));
    EXPECT_TRUE(altHoldUpdateCheck(currentTimeUs, 2 * TASK_PERIOD_HZ(ALTHOLD_TASK_RATE_HZ)));
}

// Event driven scheduling makes the task interval the estimator's, so dt has to
// be measured. It is bounded, so a first run or a starved one cannot hand the
// integrators an arbitrarily large step.
TEST_F(AltholdControlUnittest, TaskIntervalIsMeasuredAndBounded)
{
    const timeUs_t nominalUs = TASK_PERIOD_HZ(ALTHOLD_TASK_RATE_HZ);

    testTaskDeltaTimeUs = nominalUs;
    EXPECT_EQ(autopilotTaskIntervalUs(nominalUs), nominalUs);

    testTaskDeltaTimeUs = TASK_PERIOD_HZ(200);
    EXPECT_EQ(autopilotTaskIntervalUs(nominalUs), (timeUs_t)5000);

    testTaskDeltaTimeUs = TASK_PERIOD_HZ(50);
    EXPECT_EQ(autopilotTaskIntervalUs(nominalUs), (timeUs_t)20000);

    testTaskDeltaTimeUs = 0; // no measurement yet
    EXPECT_EQ(autopilotTaskIntervalUs(nominalUs), nominalUs);

    testTaskDeltaTimeUs = 10 * nominalUs;
    EXPECT_EQ(autopilotTaskIntervalUs(nominalUs), 4 * nominalUs);

    testTaskDeltaTimeUs = TASK_PERIOD_HZ(10000);
    EXPECT_EQ(autopilotTaskIntervalUs(nominalUs), nominalUs / 4);
}

// The measured interval has to reach the control law: with the same altitude
// error, a longer interval must integrate proportionally more.
TEST_F(AltholdControlUnittest, AltHoldIntegratesOverTheMeasuredInterval)
{
    auto throttleAfterOneStep = [](timeDelta_t intervalUs) {
        flightModeFlags &= ~ALT_HOLD_MODE;
        updateAltHold(currentTimeUs);   // leave alt hold, clearing the integrator
        testAltitudeCm = 0.0f;
        testTaskDeltaTimeUs = intervalUs;
        flightModeFlags |= ALT_HOLD_MODE;
        updateAltHold(currentTimeUs);   // enter, capturing a target of 0 cm
        testAltitudeCm = -100.0f;       // now 1 m below the target
        updateAltHold(currentTimeUs);   // one control step at the given interval
        return getAutopilotThrottle();
    };

    const float shortStep = throttleAfterOneStep(TASK_PERIOD_HZ(ALTHOLD_TASK_RATE_HZ));
    const float longStep = throttleAfterOneStep(4 * TASK_PERIOD_HZ(ALTHOLD_TASK_RATE_HZ));

    EXPECT_GT(longStep, shortStep);
}

TEST_F(AltholdControlUnittest, NavLegClimbFeedforwardOutlivesTheLegsCompletion)
{
    // A leg that completes mid-climb still walks its altitude ramp on, and the rate it walks it at
    // stays in the feedforward: dropping it there is a throttle step against a target still moving.
    autopilotConfigMutable()->altitudeF = 30;
    autopilotInit();
    flightModeFlags |= ALT_HOLD_MODE;
    testNavActive = true;
    testNavReached = true;
    testNavCommand.includeAltitude = true;
    testNavTargetVelCmS = (vector3_t){{0, 0, 200.0f}};
    testNavRateLimitCmS = 500.0f;
    debugMode = DEBUG_AUTOPILOT_ALTITUDE;
    updateAltHold(currentTimeUs);
    EXPECT_EQ(debug[7], 120);   // altitude_f 30 at 0.02 us per cm/s, on the ramp's 200 cm/s
}

static void enterAltHoldAt(float altitudeCm)
{
    testAltitudeCm = altitudeCm;
    flightModeFlags |= ALT_HOLD_MODE;
    updateAltHold(currentTimeUs);
}

static void runAltHoldSeconds(float seconds)
{
    const int steps = lrintf(seconds * ALTHOLD_TASK_RATE_HZ);
    for (int i = 0; i < steps; i++) {
        testMicrosUs += TASK_PERIOD_HZ(ALTHOLD_TASK_RATE_HZ);
        updateAltHold(currentTimeUs);
    }
}

TEST_F(AltholdControlUnittest, NavLegAltitudeIsIgnoredWhileThePositionControllerIsOut)
{
    autopilotConfigMutable()->altitudeF = 30;
    autopilotInit();
    enterAltHoldAt(1000.0f);
    testNavActive = true;
    testNavCommand.includeAltitude = true;
    testNavTargetAltCm = 1500.0f;
    testNavTargetVelCmS = (vector3_t){{0, 0, 200.0f}};
    testNavRateLimitCmS = 500.0f;
    debugMode = DEBUG_AUTOPILOT_ALTITUDE;

    testAutopilotInControl = false;
    runAltHoldSeconds(0.1f);
    EXPECT_EQ(debug[1], 1000);
    EXPECT_EQ(debug[7], 0);

    testAutopilotInControl = true;
    runAltHoldSeconds(0.1f);
    EXPECT_EQ(debug[1], 1500);
    EXPECT_EQ(debug[7], 120);
}

TEST_F(AltholdControlUnittest, FailsafeLandingTouchesDownAtTheLandingRate)
{
    enterAltHoldAt(800.0f);
    testFailsafePhase = FAILSAFE_LANDING;
    runAltHoldSeconds(1.0f);
    EXPECT_TRUE(autopilotIsLanding());
    EXPECT_NEAR(750.0f, autopilotLandingTargetAltitudeCm(), 1.0f);   // ap_landing_descent_rate 50 is 0.5 m/s
}

TEST_F(AltholdControlUnittest, FailsafeLandingComesDownHighUpAtTheClimbRate)
{
    enterAltHoldAt(10000.0f);
    testFailsafePhase = FAILSAFE_LANDING;
    runAltHoldSeconds(1.0f);
    EXPECT_NEAR(9500.0f, autopilotLandingTargetAltitudeCm(), 1.0f);   // alt_hold_climb_rate 50 is 5 m/s
}

TEST_F(AltholdControlUnittest, FailsafeLandingWithoutAClimbRateStillLands)
{
    altHoldConfigMutable()->climbRate = 0;
    altHoldInit();
    enterAltHoldAt(10000.0f);
    testFailsafePhase = FAILSAFE_LANDING;
    runAltHoldSeconds(1.0f);
    EXPECT_NEAR(9950.0f, autopilotLandingTargetAltitudeCm(), 1.0f);
}

TEST_F(AltholdControlUnittest, LandingTargetKeepsFallingBelowACraftThatHasStopped)
{
    enterAltHoldAt(800.0f);
    testFailsafePhase = FAILSAFE_LANDING;
    runAltHoldSeconds(3.0f);
    // a landing is never reversed, so the target runs on below a craft stuck on the ground
    EXPECT_NEAR(650.0f, autopilotLandingTargetAltitudeCm(), 1.0f);
}

TEST_F(AltholdControlUnittest, FailsafeOutsideItsLandingPhaseHoldsAltitude)
{
    // a rescue plan between nav targets: failsafe is active, but not landing
    enterAltHoldAt(2000.0f);
    testFailsafePhase = FAILSAFE_AUTOPILOT;
    // nor do the failsafe stick values move the target
    testThrottleStatus = THROTTLE_HIGH;
    rcCommand[THROTTLE] = 0.1f;
    debugMode = DEBUG_AUTOPILOT_ALTITUDE;
    runAltHoldSeconds(1.0f);
    EXPECT_FALSE(autopilotIsLanding());
    EXPECT_EQ(2000, debug[1]);
}

TEST_F(AltholdControlUnittest, EmergencyDescentLandsAtItsCommandedRate)
{
    enterAltHoldAt(2000.0f);
    altHoldSetEmergencyDescent(true, 150.0f);
    runAltHoldSeconds(0.5f);
    EXPECT_TRUE(autopilotIsLanding());
    EXPECT_NEAR(1925.0f, autopilotLandingTargetAltitudeCm(), 5.0f);
}

TEST_F(AltholdControlUnittest, FlightPlanLandingTakesOverWhereTheNavLegLeftTheAltitude)
{
    enterAltHoldAt(2000.0f);
    testNavActive = true;
    testNavCommand.includeAltitude = true;
    testNavTargetAltCm = 1980.0f;
    runAltHoldSeconds(0.1f);

    testNavLanding = true;
    testNavLandingRateCmS = 50.0f;
    runAltHoldSeconds(1.0f);
    EXPECT_TRUE(autopilotIsLanding());
    EXPECT_NEAR(1930.0f, autopilotLandingTargetAltitudeCm(), 1.0f);
}

TEST_F(AltholdControlUnittest, LandingEndsWhenAltHoldTakesTheAltitudeBack)
{
    enterAltHoldAt(800.0f);
    testFailsafePhase = FAILSAFE_LANDING;
    runAltHoldSeconds(0.5f);
    testFailsafePhase = FAILSAFE_IDLE;
    runAltHoldSeconds(0.01f);
    EXPECT_FALSE(autopilotIsLanding());

    // the next landing starts from wherever alt hold then holds, not from the old target
    testFailsafePhase = FAILSAFE_LANDING;
    runAltHoldSeconds(0.01f);
    EXPECT_NEAR(774.5f, autopilotLandingTargetAltitudeCm(), 1.0f);
}

TEST_F(AltholdControlUnittest, LandingEndsSoonAfterItsOwnerStopsAsking)
{
    const landingProfile_t profile = { .touchdownRateCmS = 100.0f, .maxRateCmS = 100.0f };
    testAltitudeCm = 1000.0f;
    autopilotLand(&profile, 1000.0f, 10000);
    testMicrosUs += 50000;
    EXPECT_TRUE(autopilotIsLanding());
    testMicrosUs += 100000;
    EXPECT_FALSE(autopilotIsLanding());
}

TEST_F(AltholdControlUnittest, OldLandingRequestStaysExpiredAfterTheTimerWraps)
{
    const landingProfile_t profile = { .touchdownRateCmS = 100.0f, .maxRateCmS = 100.0f };
    testAltitudeCm = 1000.0f;
    autopilotLand(&profile, 1000.0f, 10000);
    testMicrosUs += 40u * 60u * 1000000u;
    EXPECT_FALSE(autopilotIsLanding());
}

TEST_F(AltholdControlUnittest, NextLandingStartsAfreshAfterAnAltitudeCommandOrResetWithoutAnyCheckBetween)
{
    // every call below shares one timestamp, as if a full timer wrap had passed between landings
    const landingProfile_t profile = { .touchdownRateCmS = 100.0f, .maxRateCmS = 100.0f };
    testAltitudeCm = 1000.0f;
    autopilotLand(&profile, 1000.0f, 100000);

    altitudeControl(1000.0f, 100000, 0.0f, 100.0f);
    autopilotLand(&profile, 3000.0f, 100000);
    EXPECT_NEAR(2990.0f, autopilotLandingTargetAltitudeCm(), 0.01f);

    resetAltitudeControl();
    autopilotLand(&profile, 1000.0f, 100000);
    EXPECT_NEAR(990.0f, autopilotLandingTargetAltitudeCm(), 0.01f);
}

TEST_F(AltholdControlUnittest, LandingProfileSpeedsUpWithHeight)
{
    const landingProfile_t profile = { .touchdownRateCmS = 100.0f, .maxRateCmS = 500.0f };
    auto firstStepDropCm = [&profile](float altitudeCm) {
        testMicrosUs += 1000000;   // a fresh landing each time
        testAltitudeCm = altitudeCm;
        autopilotLand(&profile, altitudeCm, 100000);
        return altitudeCm - autopilotLandingTargetAltitudeCm();
    };
    EXPECT_NEAR(10.0f, firstStepDropCm(500.0f), 0.01f);
    EXPECT_NEAR(10.0f, firstStepDropCm(1000.0f), 0.01f);
    EXPECT_NEAR(30.0f, firstStepDropCm(3000.0f), 0.01f);
    EXPECT_NEAR(50.0f, firstStepDropCm(5000.0f), 0.01f);
    EXPECT_NEAR(50.0f, firstStepDropCm(20000.0f), 0.01f);
}

// STUBS

extern "C" {
    uint8_t armingFlags = 0;
    int16_t debug[DEBUG16_VALUE_COUNT];
    uint8_t debugMode;
    uint16_t flightModeFlags = 0;
    uint8_t stateFlags = 0;

    acc_t acc;
    attitudeEulerAngles_t attitude;
    gpsSolutionData_t gpsSol;
    gyro_t gyro;

    float testAltitudeCm = 0.0f;
    float testAltitudeDerivativeCmS = 0.0f;
    float testAltitudeAccelerationCmS = 0.0f;
    float testCosTiltAngle = 1.0f;
    throttleStatus_e testThrottleStatus = THROTTLE_LOW;

    float getAltitudeCm(void) { return testAltitudeCm; }
    float getAltitudeDerivative(void) { return testAltitudeDerivativeCmS; }
    float getAltitudeCmControl(void) { return testAltitudeCm; }
    float getAltitudeAccelerationControl(void) { return testAltitudeAccelerationCmS; }
    float getAltitudeDerivativeControl(void) { return testAltitudeDerivativeCmS; }
    float getCosTiltAngle(void) { return testCosTiltAngle; }
    float getGpsDataIntervalSeconds(void) { return 0.01f; }

    float rcCommand[4];
    bool imuIsHeadingValid(void) { return true; }

    bool gpsHasNewData(uint16_t* gpsStamp) {
        UNUSED(*gpsStamp);
        return true;
    }
    float getSetpointRate(int axis)
    {
        UNUSED(axis);
        return 0.0f;
    }

    float getMaxRcRate(int axis)
    {
        UNUSED(axis);
        return 720.0f; // nonzero: autopilotInit divides maxVelocity by this
    }

    void GPS_distance2d(const gpsLocation_t* /*from*/, const gpsLocation_t* /*to*/, vector2_t* /*dest*/) { }

    static positionEstimate3d_t stubEstimate = {};

    const positionEstimate3d_t *positionEstimatorGetEstimate(void) { return &stubEstimate; }
    void positionEstimatorEnableXY(bool /*enable*/) { }
    bool positionEstimatorIsValidXY(void) { return false; }

    bool testEstimatorUpdatePending = false;
    bool positionEstimatorTakeUpdate(positionEstimatorConsumer_e /*consumer*/)
    {
        const bool pending = testEstimatorUpdatePending;
        testEstimatorUpdatePending = false;
        return pending;
    }

    void positionNavInit(void) { }
    void positionNavReset(void) { }
    void positionNavUpdate(float /*dt*/, const positionEstimate3d_t * /*est*/) { }
    bool testNavActive = false;
    bool testNavReached = false;
    positionNavCommand_t testNavCommand;
    vector3_t testNavTargetVelCmS;
    float testNavTargetAltCm = 0.0f;
    float testNavRateLimitCmS = 0.0f;
    bool positionNavHasActiveTarget(void) { return testNavActive; }
    bool positionNavTargetReached(void) { return testNavReached; }
    vector3_t positionNavGetTargetVelocityCmS(void) { return testNavTargetVelCmS; }
    float positionNavGetTargetAltitudeCm(void) { return testNavTargetAltCm; }
    float positionNavGetVerticalRateLimitCmS(void) { return testNavRateLimitCmS; }
    const positionNavCommand_t *positionNavGetActiveCommand(void) { return testNavActive ? &testNavCommand : NULL; }
    bool testAutopilotInControl = true;
    bool isAutopilotInControl(void) { return testAutopilotInControl; }

    void parseRcChannels(const char *input, rxConfig_t *rxConfig) {
        UNUSED(input);
        UNUSED(rxConfig);
    }

    // The alt hold task is event driven, so its interval is whatever the position
    // estimator delivers. Tests set this to check that dt is measured, not assumed.
    timeDelta_t testTaskDeltaTimeUs = TASK_PERIOD_HZ(ALTHOLD_TASK_RATE_HZ);

    timeDelta_t getTaskDeltaTimeUs(taskId_e taskId)
    {
        UNUSED(taskId);
        return testTaskDeltaTimeUs;
    }

    throttleStatus_e calculateThrottleStatus() { return testThrottleStatus; }
}
