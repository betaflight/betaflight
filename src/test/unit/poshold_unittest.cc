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
#include <string.h>
#include <math.h>

extern "C" {

    #include "platform.h"
    #include "build/debug.h"
    #include "pg/pg_ids.h"

    #include "common/axis.h"
    #include "common/filter.h"
    #include "common/maths.h"
    #include "common/vector.h"

    #include "fc/rc_controls.h"
    #include "fc/runtime_config.h"

    #include "flight/imu.h"
    #include "flight/pid.h"
    #include "flight/position.h"
    #include "flight/position_estimator.h"
    #include "flight/position_nav.h"

    #include "io/gps.h"

    #include "rx/rx.h"
    #include "scheduler/scheduler.h"
    #include "sensors/acceleration.h"
    #include "sensors/gyro.h"

    #include "pg/autopilot.h"
    #include "pg/pos_hold.h"
    #include "flight/autopilot.h"
    #include "flight/pos_hold.h"

    PG_REGISTER(autopilotConfig_t, autopilotConfig, PG_AUTOPILOT, 0);
    PG_REGISTER(posHoldConfig_t, posHoldConfig, PG_POSHOLD_CONFIG, 0);
    PG_REGISTER(positionConfig_t, positionConfig, PG_POSITION, 0);
    PG_REGISTER(gyroConfig_t, gyroConfig, PG_GYRO_CONFIG, 0);
    PG_REGISTER(rcControlsConfig_t, rcControlsConfig, PG_RC_CONTROLS_CONFIG, 0);

    timeUs_t micros(void) { return 0; }

    // Test-controllable estimate
    static positionEstimate3d_t testEstimate;

    const positionEstimate3d_t *positionEstimatorGetEstimate(void) {
        return &testEstimate;
    }
    void positionEstimatorEnableXY(bool enable) { UNUSED(enable); }
    bool positionEstimatorIsValidXY(void) { return testEstimate.isValidXY; }
    bool positionEstimatorTakeUpdate(positionEstimatorConsumer_e) { return false; }
    static bool mockHeadingRequired = false;
    bool positionEstimatorIsHeadingRequired(void) { return mockHeadingRequired; }

    // Nav stubs: default to no active navigation (plain position hold);
    // yaw-control tests drive them via the mockNav* variables.
    static bool mockNavHasActiveTarget = false;
    static positionNavCommand_t mockNavCommand;
    static vector3_t mockTargetVelCmS;

    void positionNavInit(void) { }
    void positionNavReset(void) { }
    static int positionNavUpdateCalls;
    void positionNavUpdate(float /*dt*/, const positionEstimate3d_t * /*est*/) { positionNavUpdateCalls++; }
    bool positionNavHasActiveTarget(void) { return mockNavHasActiveTarget; }
    bool positionNavTargetReached(void) { return false; }
    vector3_t positionNavGetTargetVelocityCmS(void) { return mockTargetVelCmS; }
    const positionNavCommand_t *positionNavGetActiveCommand(void) { return mockNavHasActiveTarget ? &mockNavCommand : NULL; }

    float getAltitudeCm(void) { return 0.0f; }
    float getAltitudeDerivative(void) { return 0.0f; }
    float getAltitudeCmControl(void) { return 0.0f; }
    float getAltitudeDerivativeControl(void) { return 0.0f; }
    float getAltitudeAccelerationControl(void) { return 0.0f; }
    float getCosTiltAngle(void) { return 1.0f; }

    uint8_t armingFlags = 0;
    int16_t debug[DEBUG16_VALUE_COUNT];
    uint8_t debugMode;
    uint16_t flightModeFlags = 0;
    uint8_t stateFlags = 0;

    acc_t acc;
    attitudeEulerAngles_t attitude;
    gpsSolutionData_t gpsSol;
    gyro_t gyro;
    float rcCommand[4];
    static bool mockHeadingValid = true;
    bool imuIsHeadingValid(void) { return mockHeadingValid; }

    bool failsafeIsActive(void) { return false; }

    void parseRcChannels(const char *input, rxConfig_t *rxConfig) {
        UNUSED(input);
        UNUSED(rxConfig);
    }


    float simulatedStickRoll = 0.0f;
    float simulatedStickPitch = 0.0f;
    float getSetpointRate(int axis)
    {
        if (axis == FD_ROLL) {
            return simulatedStickRoll;
        }
        if (axis == FD_PITCH) {
            return simulatedStickPitch;
        }
        return 0.0f;
    }

    float simulatedMaxRcRate = 720.0f;
    float getMaxRcRate(int axis)
    {
        UNUSED(axis);
        return simulatedMaxRcRate; // full-stick maps to this rate; autopilotInit scales maxVelocity by it
    }

    // TASK_POSHOLD is rescheduled to the flow sensor's data rate, so the loop
    // interval is not always POSHOLD_TASK_RATE_HZ. Tests set this to check that
    // the rate-dependent parts of the loop hold up.
    int simulatedTaskRateHz = 100;
    timeDelta_t getTaskDeltaTimeUs(taskId_e taskId)
    {
        UNUSED(taskId);
        return 1000000 / simulatedTaskRateHz;
    }

    throttleStatus_e calculateThrottleStatus() {
        return THROTTLE_LOW;
    }

    float getRcDeflectionAbs(uint8_t) { return 0.0f; }
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

static const int SETTLE_ITERATIONS = 200;

static void runIterations(int n)
{
    for (int i = 0; i < n; i++) {
        positionControl();
    }
}

static void initAndSettleAt(float eastCm, float northCm, int16_t yawDecidegrees)
{
    memset(&testEstimate, 0, sizeof(testEstimate));
    testEstimate.isValidXY = true;
    testEstimate.trustXY = 1.0f;
    testEstimate.position.x = eastCm;
    testEstimate.position.y = northCm;

    attitude.values.yaw   = yawDecidegrees;
    attitude.values.pitch = 0;
    attitude.values.roll  = 0;

    autopilotConfig_t *cfg = autopilotConfigMutable();
    cfg->positionP  = 30;
    cfg->positionI  = 30;
    cfg->positionD  = 30;
    cfg->positionA  = 30;
    cfg->positionF  = 30;
    cfg->maxVelocity = 500;   // 5 m/s full-stick target; drives the stick-velocity gain
    cfg->stopThreshold = 5;
    cfg->maxAngle   = 30;
    cfg->hoverThrottle = 1500;
    cfg->throttleMin   = 1000;
    cfg->throttleMax   = 2000;
    cfg->altitudeP = 30;
    cfg->altitudeI = 30;
    cfg->altitudeD = 30;
    cfg->altitudeA = 30;
    cfg->altitudeF = 30;
    cfg->landingAltitudeM = 5;
    cfg->yawP = 30;
    cfg->maxYawRate =150;
cfg->stickDeadband = 50;

    autopilotInit();
    resetPositionControl(100);

    runIterations(SETTLE_ITERATIONS);
}

class PosHoldTest : public ::testing::Test {
protected:
    void SetUp() override {
        memset(&attitude, 0, sizeof(attitude));
        memset(&testEstimate, 0, sizeof(testEstimate));
        memset(autopilotAngle, 0, sizeof(float) * RP_AXIS_COUNT);
        memset(&gyro, 0, sizeof(gyro));
        memset(&mockNavCommand, 0, sizeof(mockNavCommand));
        mockNavHasActiveTarget = false;
        mockTargetVelCmS = (vector3_t){{0.0f, 0.0f, 0.0f}};
        flightModeFlags = 0;
        armingFlags = 0;
        simulatedTaskRateHz = 100;
        mockHeadingRequired = false;
        mockHeadingValid = true;
        pitchForwardOverride(false);
        updatePosHold(0);
    }
};

// -- Basic sanity --

TEST_F(PosHoldTest, InvalidEstimateReturnsFalse)
{
    initAndSettleAt(0, 0, 0);
    testEstimate.isValidXY = false;
    EXPECT_FALSE(positionControl());
}

TEST_F(PosHoldTest, ValidEstimateReturnsTrue)
{
    initAndSettleAt(0, 0, 0);
    EXPECT_TRUE(positionControl());
}

TEST_F(PosHoldTest, PitchForwardKeepsTheNavCommandUpdating)
{
    // Alt hold keeps flying the nav command's altitude ramp through a heading-recovery pitch-forward,
    // so the ramp and its feedforward must keep moving rather than freeze where they were.
    initAndSettleAt(0, 0, 0);
    pitchForwardOverride(true);
    const int callsBefore = positionNavUpdateCalls;
    runIterations(10);
    EXPECT_NEAR(autopilotAngle[AI_PITCH], 35.0f, 0.01f);
    EXPECT_EQ(positionNavUpdateCalls, callsBefore + 10);
    pitchForwardOverride(false);
}

TEST_F(PosHoldTest, PitchForwardRecoveryRunsWithInvalidHeading)
{
    initAndSettleAt(0, 0, 0);
    mockHeadingRequired = true;
    mockHeadingValid = true;
    ENABLE_ARMING_FLAG(ARMED);
    flightModeFlags |= POS_HOLD_MODE;
    updatePosHold(0);
    ASSERT_TRUE(isAutopilotInControl());

    mockHeadingValid = false;
    pitchForwardOverride(true);
    for (int i = 0; i < SETTLE_ITERATIONS; i++) {
        updatePosHold(i * 10000);
    }

    EXPECT_TRUE(isAutopilotInControl());
    EXPECT_NEAR(0.0f, autopilotAngle[AI_ROLL], 0.01f);
    EXPECT_NEAR(35.0f, autopilotAngle[AI_PITCH], 0.01f);
}

TEST_F(PosHoldTest, LevelHeadingRecoveryClimbsWithInvalidHeading)
{
    // A rescue with no heading climbs level before it pitches forward: position control cannot hold
    // the craft, but the nav command's altitude ramp must still be flown.
    initAndSettleAt(0, 0, 0);
    mockHeadingRequired = true;
    mockHeadingValid = false;
    ENABLE_ARMING_FLAG(ARMED);
    flightModeFlags |= POS_HOLD_MODE;
    updatePosHold(0);
    ASSERT_FALSE(isAutopilotInControl());

    autopilotHeadingRecovery(true, 0.0f);
    const int callsBefore = positionNavUpdateCalls;
    for (int i = 1; i <= 10; i++) {
        updatePosHold(i * 10000);
    }

    EXPECT_TRUE(isAutopilotInControl());
    EXPECT_EQ(positionNavUpdateCalls, callsBefore + 10);
    EXPECT_NEAR(0.0f, autopilotAngle[AI_ROLL], 0.01f);
    EXPECT_NEAR(0.0f, autopilotAngle[AI_PITCH], 0.01f);
    autopilotHeadingRecovery(false, 0.0f);
}

TEST_F(PosHoldTest, InvalidHeadingStillBlocksNormalPositionControl)
{
    initAndSettleAt(0, 0, 0);
    mockHeadingRequired = true;
    mockHeadingValid = true;
    ENABLE_ARMING_FLAG(ARMED);
    flightModeFlags |= POS_HOLD_MODE;
    updatePosHold(0);
    ASSERT_TRUE(isAutopilotInControl());

    mockHeadingValid = false;
    pitchForwardOverride(false);
    updatePosHold(10000);

    EXPECT_FALSE(isAutopilotInControl());
    EXPECT_NEAR(0.0f, autopilotAngle[AI_ROLL], 0.01f);
    EXPECT_NEAR(0.0f, autopilotAngle[AI_PITCH], 0.01f);
}

TEST_F(PosHoldTest, StationaryAtTargetProducesNearZeroOutput)
{
    initAndSettleAt(0, 0, 0);
    runIterations(SETTLE_ITERATIONS);

    EXPECT_NEAR(autopilotAngle[AI_ROLL],  0.0f, 0.01f);
    EXPECT_NEAR(autopilotAngle[AI_PITCH], 0.0f, 0.01f);
}

// -- Flyaway detection --

TEST_F(PosHoldTest, FlyawayDetectionRetriesOnceThenTriggers)
{
    initAndSettleAt(0, 0, 0);

    // Progressive runaway at a constant 15 m/s (bad-mag style): the estimate
    // keeps moving and never meets the braking stop/stall conditions, so the
    // fence has to catch it in BOTH the settled phase (first sustained trip,
    // which spends the one-shot retry) and the post-retry braking phase
    // (second trip, which must fail). No artificial settling in between.
    bool failed = false;
    int failedAt = -1;
    for (int i = 0; i < 800 && !failed; i++) {
        testEstimate.position.x += 15.0f;      // 15 cm per 10 ms tick
        testEstimate.velocity.x = 1500.0f;
        failed = !positionControl();
        failedAt = i;
    }
    EXPECT_TRUE(failed);
    // The failure must land AFTER the retry re-anchored (first sustained trip
    // is ~2.3 s in): a single trip alone no longer fails the hold.
    EXPECT_GT(failedAt, 300);
}

TEST_F(PosHoldTest, SingleOutlierFixIsAbsorbedHoldingLastOutput)
{
    initAndSettleAt(0, 0, 0);
    const float rollBefore = autopilotAngle[AI_ROLL];
    const float pitchBefore = autopilotAngle[AI_PITCH];

    // A single 30 m multipath spike, well beyond the 20 m fence.
    testEstimate.position.x = 3000.0f;
    EXPECT_TRUE(positionControl());
    // The spike is not fed to the PIDs: the previous output is held, no
    // lunge toward the angle clamp and no POSHOLD FAIL.
    EXPECT_NEAR(autopilotAngle[AI_ROLL], rollBefore, 0.01f);
    EXPECT_NEAR(autopilotAngle[AI_PITCH], pitchBefore, 0.01f);

    // The next fixes are normal again: control simply carries on.
    testEstimate.position.x = 0.0f;
    for (int i = 0; i < 100; i++) {
        EXPECT_TRUE(positionControl());
    }
}

TEST_F(PosHoldTest, ResumeAfterFrozenExcursionDoesNotSpikeTheOutput)
{
    initAndSettleAt(0, 0, 0);

    // real motion first, so the A-term history holds a meaningful velocity
    testEstimate.velocity.x = 300.0f;
    for (int i = 0; i < 50; i++) {
        EXPECT_TRUE(positionControl());
    }

    // a sub-latch excursion freezes the output; meanwhile the craft stops,
    // so the frozen A-term history goes badly stale
    testEstimate.position.x = 3000.0f;
    testEstimate.velocity.x = 0.0f;
    for (int i = 0; i < 80; i++) {   // 0.8 s, inside the 1 s latch window
        EXPECT_TRUE(positionControl());
    }
    const float rollFrozen = autopilotAngle[AI_ROLL];

    // Resume. previousVelocity was not refreshed during the frozen window, so
    // without the A-term one-shot re-baseline the loop would differentiate the
    // 300 cm/s of stale velocity into an enormous acceleration term and slam the
    // angle to maxAngle. The one-shot forces A = 0 for the first resumed loop, so
    // the output reflects the now-stopped craft rather than a spike.
    testEstimate.position.x = 0.0f;
    EXPECT_TRUE(positionControl());
    EXPECT_LT(fabsf(autopilotAngle[AI_ROLL]), fabsf(rollFrozen)); // no upward spike past the held value
    EXPECT_LT(fabsf(autopilotAngle[AI_ROLL]), 5.0f);             // settles toward the stopped state
}

// -- Displacement response: heading North (yaw = 0) --

TEST_F(PosHoldTest, EastDisplacementProducesNegativeRollResponse)
{
    initAndSettleAt(0, 0, 0);

    // Drifting East requires a leftward correction (Negative Roll)
    testEstimate.position.x = 100.0f;
    runIterations(SETTLE_ITERATIONS);

    EXPECT_LT(autopilotAngle[AI_ROLL], 0.0f); // Verifies output is  negative (Roll Left)
    EXPECT_NEAR(autopilotAngle[AI_PITCH], 0.0f, 0.5f);
}
TEST_F(PosHoldTest, WestDisplacementProducesPositiveRollResponse)
{
    initAndSettleAt(0, 0, 0);

    // Drifting West requires a rightward correction (Positive Roll)
    testEstimate.position.x = -100.0f;
    runIterations(SETTLE_ITERATIONS);

    EXPECT_GT(autopilotAngle[AI_ROLL], 0.0f); // Must be strictly POSITIVE (Roll Right)
    EXPECT_NEAR(autopilotAngle[AI_PITCH], 0.0f, 0.5f);
}

TEST_F(PosHoldTest, NortDisplacementProducesNegativePitchResponse)
{
    initAndSettleAt(0, 0, 0);

    // Drifting South requires a forward correction (Positive Pitch)
    testEstimate.position.y = 100.0f;
    runIterations(SETTLE_ITERATIONS);

    EXPECT_NEAR(autopilotAngle[AI_ROLL], 0.0f, 0.5f);
    EXPECT_LT(autopilotAngle[AI_PITCH], 0.0f); // Must be Negative (Pitch Back)
}

TEST_F(PosHoldTest, SouthDisplacementProducesPositivePitchResponse)
{
    initAndSettleAt(0, 0, 0);

    // Drifting South requires a forward correction (Positive Pitch)
    testEstimate.position.y = -100.0f;
    runIterations(SETTLE_ITERATIONS);

    EXPECT_NEAR(autopilotAngle[AI_ROLL], 0.0f, 0.5f);
    EXPECT_GT(autopilotAngle[AI_PITCH], 0.0f); // Must be positive (Pitch Forward)
}

// -- Velocity damping (P term) --

TEST_F(PosHoldTest, EastwardVelocityProducesOpposingRoll)
{
    initAndSettleAt(0, 0, 0);

    testEstimate.velocity.x = 50.0f;
    runIterations(SETTLE_ITERATIONS);

    EXPECT_NE(autopilotAngle[AI_ROLL], 0.0f);
}

TEST_F(PosHoldTest, EastVelocityProducesNegativeRollResponse)
{
    initAndSettleAt(0, 0, 0);

    // drifting East requires a leftward braking lean (Negative Roll)
    testEstimate.velocity.x = 50.0f;
    runIterations(SETTLE_ITERATIONS);

    EXPECT_LT(autopilotAngle[AI_ROLL], 0.0f); // Roll must be NEGATIVE (Roll Left)
    EXPECT_NEAR(autopilotAngle[AI_PITCH], 0.0f, 0.1f); // Pitch must be flat
}

TEST_F(PosHoldTest, WestVelocityProducesBrakingRollResponse)
{
    initAndSettleAt(0, 0, 0);

    // drifting West requires a rightward roll (Positive Roll)
    testEstimate.velocity.x = -50.0f;
    runIterations(SETTLE_ITERATIONS);

    EXPECT_GT(autopilotAngle[AI_ROLL], 0.0f); // Roll must be POSITIVE (Roll Right)
    EXPECT_NEAR(autopilotAngle[AI_PITCH], 0.0f, 0.1f); // Pitch must be flat
}


// -- Heading rotation: verify body-frame transform --
 TEST_F(PosHoldTest, DynamicHeadingRotationUnderDrift)
{
    // PHASE 1: Initialize with nose pointed due EAST (900 decidegrees)
    initAndSettleAt(0, 0, 900);

    // Drone drifts East
    testEstimate.position.x = 100.0f;
    runIterations(SETTLE_ITERATIONS);

    EXPECT_LT(autopilotAngle[AI_PITCH], 0.0f);        // Pitch must be  NEGATIVE (Pitch Back)
    EXPECT_NEAR(autopilotAngle[AI_ROLL], 0.0f, 0.1f);  // Roll must stay flat

    // PHASE 2: Pivot the nose to due NORTH (0 decidegrees) mid-flight
    // maintain the exact same 100.0f East displacement
    attitude.values.yaw = 0;
    runIterations(SETTLE_ITERATIONS);

    EXPECT_NEAR(autopilotAngle[AI_PITCH], 0.0f, 0.1f); // Pitch  must now be flat
    EXPECT_LT(autopilotAngle[AI_ROLL], 0.0f);         // Roll must now be NEGATIVE (Roll Left)
}

TEST_F(PosHoldTest, HeadingSouthReversesRollSign)
{
    // 1. Nose pointed North: Drifting East requires Roll Left (Negative)
    initAndSettleAt(0, 0, 0);
    testEstimate.position.x = 100.0f;
    runIterations(SETTLE_ITERATIONS);
    EXPECT_LT(autopilotAngle[AI_ROLL], 0.0f);

    // 2. Nose pointed South: Drifting East requires Roll Right (Positive)
    initAndSettleAt(0, 0, 1800);
    testEstimate.position.x = 100.0f;
    runIterations(SETTLE_ITERATIONS);

    EXPECT_GT(autopilotAngle[AI_ROLL], 0.0f); // Roll must be  POSITIVE (Roll Right)
    EXPECT_NEAR(autopilotAngle[AI_PITCH], 0.0f, 0.1f); // Pitch  must be flat
}



// -- Sticks active reduces the response --

TEST_F(PosHoldTest, SticksActiveButCentered)
{
    initAndSettleAt(0, 0, 0);
    testEstimate.position.x = 100.0f; // Drone is offset to the right
    runIterations(SETTLE_ITERATIONS);

    // Ensure sticks are simulated as perfectly centered
    simulatedStickRoll = 0.0f;
    simulatedStickPitch = 0.0f;

    setSticksActiveStatus(true);
    runIterations(SETTLE_ITERATIONS);

    // Centred sticks command zero target velocity, and the anchor-off virtual
    // distance error is reset on stick engagement, so P, D, A and F are all 0.
    // Sticks-active uses the I_FREEZE policy, which retains (does not accumulate)
    // the distance integral built up while holding the 1 m offset before the
    // sticks engaged; that frozen integral is the whole residual lean:
    //   Ki * integral = (30 * 0.00017) * (-100 cm * 200 * 10 ms) = -1.02 deg
    EXPECT_NEAR(autopilotAngle[AI_ROLL], -1.02f, 0.01f);
    EXPECT_NEAR(autopilotAngle[AI_PITCH], 0.0f, 0.01f);
}

TEST_F(PosHoldTest, EstimateValidityTransitionsUnavailableAvailableUnavailable)
{
    initAndSettleAt(0, 0, 0);

    testEstimate.isValidXY = false;
    EXPECT_FALSE(positionControl());

    testEstimate.isValidXY = true;
    testEstimate.position.x = 80.0f;
    runIterations(SETTLE_ITERATIONS);
    EXPECT_TRUE(positionControl());
    EXPECT_NE(autopilotAngle[AI_ROLL], 0.0f);

    testEstimate.isValidXY = false;
    EXPECT_FALSE(positionControl());
}

TEST_F(PosHoldTest, VelocityTransitionSimulatesFallbackAndRecovery)
{
    initAndSettleAt(0, 0, 0);

    testEstimate.velocity.x = 120.0f;
    runIterations(SETTLE_ITERATIONS);
    const float highVelocityRoll = autopilotAngle[AI_ROLL];
    EXPECT_NE(highVelocityRoll, 0.0f);

    testEstimate.velocity.x = 20.0f;
    runIterations(SETTLE_ITERATIONS);
    const float lowVelocityRoll = autopilotAngle[AI_ROLL];
    EXPECT_LT(fabsf(lowVelocityRoll), fabsf(highVelocityRoll));

    testEstimate.velocity.x = 0.0f;
    runIterations(SETTLE_ITERATIONS);
    // With the craft stopped the damping subsides further, toward the settled hold.
    EXPECT_LT(fabsf(autopilotAngle[AI_ROLL]), fabsf(lowVelocityRoll));
    EXPECT_NEAR(autopilotAngle[AI_ROLL], 0.0f, 0.5f);
}

// -- Feedforward (stick push) is a term of its own, apart from damping --

TEST_F(PosHoldTest, FeedforwardProducesStickProportionalLean)
{
    initAndSettleAt(0, 0, 0);

    // Craft stationary at target, so pidP and pidD are both ~0; the lean comes
    // from the F feedforward driven by the stick-commanded target velocity.
    setSticksActiveStatus(true);

    simulatedStickRoll = 100.0f;
    runIterations(SETTLE_ITERATIONS);
    const float leanSmall = autopilotAngle[AI_ROLL];

    simulatedStickRoll = 200.0f;
    runIterations(SETTLE_ITERATIONS);
    const float leanLarge = autopilotAngle[AI_ROLL];

    EXPECT_GT(fabsf(leanSmall), 0.5f);                 // a real push, not noise
    EXPECT_GT(fabsf(leanLarge), fabsf(leanSmall) + 1.0f); // twice the stick, more lean
}

// With no stick input the commanded target velocity, and therefore the F
// feedforward, must be zero. sticksMoveTarget() latches its last value as the
// stick eases back through the deadband; that residue must not stay driving F.
TEST_F(PosHoldTest, FeedforwardZeroWhenSticksInactive)
{
    initAndSettleAt(0, 0, 0);
    debugMode = DEBUG_AUTOPILOT_PID; // slot 6 carries pidF on the debug axis (East here) * 10

    // Deflect the roll stick, then centre it and release.
    setSticksActiveStatus(true);
    simulatedStickRoll = 150.0f;
    runIterations(50);
    simulatedStickRoll = 0.0f;
    setSticksActiveStatus(false);
    runIterations(SETTLE_ITERATIONS);

    EXPECT_EQ(debug[6], 0); // pidF, flat with no stick input
    debugMode = DEBUG_NONE;
}

// Guards the fix: on stick release the stale target velocity is zeroed, so the
// feedforward can't keep pushing in the direction of travel and fight braking.
TEST_F(PosHoldTest, ReleaseDropsFeedforwardSoBrakingOpposesMotion)
{
    initAndSettleAt(0, 0, 0);

    // Cruise East under a large stick deflection while actually moving East.
    setSticksActiveStatus(true);
    simulatedStickRoll = 300.0f;
    testEstimate.velocity.x = 150.0f;
    runIterations(SETTLE_ITERATIONS);

    // Release the stick but the craft is still moving East at the moment of release.
    setSticksActiveStatus(false);
    simulatedStickRoll = 0.0f;
    testEstimate.velocity.x = 150.0f;
    positionControl(); // first braking loop

    // Must lean West (negative roll) to brake. If the feedforward push survived
    // the release it would dominate and roll would be positive (still pushing East).
    EXPECT_LT(autopilotAngle[AI_ROLL], 0.0f);
}

// -- Braking exit threshold (ap_stop_threshold, default 10%) --
// Slot 6 of DEBUG_AUTOPILOT_STOP carries the apStatusFlags bitfield; a settled
// hold sets AP_STATUS_POSITION_HELD, and a braking entry additionally sets
// AP_STATUS_BRAKING.
//
// A stick release always enters braking; there is no entry-speed gate. The
// threshold is a percentage of the entry speed, floored at BRAKING_EXIT_SPEED_MIN
// (1 cm/s), and braking ends once the speed falls below that fraction of the
// speed it started with.
static const int BRAKING_STATUS_HELD    = (1 << 3); // AP_STATUS_POSITION_HELD
static const int BRAKING_STATUS_BRAKING = (1 << 3) | (1 << 5); // AP_STATUS_POSITION_HELD | AP_STATUS_BRAKING
static const float BRAKING_EXIT_SPEED_MIN_CMS = 1.0f;

TEST_F(PosHoldTest, EntrySpeedAboveStopThresholdStartsBraking)
{
    initAndSettleAt(0, 0, 0);
    debugMode = DEBUG_AUTOPILOT_STOP;

    // Release the sticks while carrying 40 cm/s East, well above the 5 cm/s stop
    // threshold: the hold must start in braking mode to arrest it.
    setSticksActiveStatus(true);
    testEstimate.velocity.x = 40.0f;
    runIterations(50);
    setSticksActiveStatus(false);
    positionControl(); // capture the point and decide whether to brake

    EXPECT_EQ(debug[6], BRAKING_STATUS_BRAKING);
    debugMode = DEBUG_NONE;
}

TEST_F(PosHoldTest, EntrySpeedBelowTheExitFloorHoldsImmediately)
{
    initAndSettleAt(0, 0, 0);
    debugMode = DEBUG_AUTOPILOT_STOP;

    // Same release, but at half the 1 cm/s exit floor. Braking is still entered,
    // and the exit test on the same call finds the craft already stopped, so the
    // hold locks the captured point with full P authority rather than dragging
    // the target to the craft.
    setSticksActiveStatus(true);
    testEstimate.velocity.x = BRAKING_EXIT_SPEED_MIN_CMS / 2.0f;
    runIterations(50);
    setSticksActiveStatus(false);
    positionControl();

    EXPECT_EQ(debug[6], BRAKING_STATUS_HELD);
    debugMode = DEBUG_NONE;
}

TEST_F(PosHoldTest, StopThresholdSettingSetsTheBrakingExitSpeed)
{
    initAndSettleAt(0, 0, 0);
    debugMode = DEBUG_AUTOPILOT_STOP;
    autopilotConfigMutable()->stopThreshold = 50; // exit at half the entry speed

    setSticksActiveStatus(true);
    testEstimate.velocity.x = 40.0f;
    runIterations(50);
    setSticksActiveStatus(false);
    positionControl();
    EXPECT_EQ(debug[6], BRAKING_STATUS_BRAKING); // exit speed is 20 cm/s

    // Still above the exit speed, so braking continues.
    testEstimate.velocity.x = 21.0f;
    positionControl();
    EXPECT_EQ(debug[6], BRAKING_STATUS_BRAKING);

    // Below it: the stopped point becomes the hold target.
    testEstimate.velocity.x = 19.0f;
    positionControl();
    EXPECT_EQ(debug[6], BRAKING_STATUS_HELD);
    debugMode = DEBUG_NONE;
}

TEST_F(PosHoldTest, LowerStopThresholdBrakesForLonger)
{
    initAndSettleAt(0, 0, 0);
    debugMode = DEBUG_AUTOPILOT_STOP;
    autopilotConfigMutable()->stopThreshold = 10; // exit at a tenth of entry speed

    setSticksActiveStatus(true);
    testEstimate.velocity.x = 40.0f;
    runIterations(50);
    setSticksActiveStatus(false);
    positionControl();

    // 19 cm/s ended braking at 50%; at 10% the exit speed is 4 cm/s, so the same
    // speed must still be braking.
    testEstimate.velocity.x = 19.0f;
    positionControl();
    EXPECT_EQ(debug[6], BRAKING_STATUS_BRAKING);

    testEstimate.velocity.x = 3.0f;
    positionControl();
    EXPECT_EQ(debug[6], BRAKING_STATUS_HELD);
    debugMode = DEBUG_NONE;
}

TEST_F(PosHoldTest, GpsRescueFromPosHoldDoesNotSteerToAStaleHeading)
{
    initAndSettleAt(0.0f, 0.0f, 2150);
    armingFlags = ARMED;

    flightModeFlags = POS_HOLD_MODE;
    for (int i = 0; i < SETTLE_ITERATIONS; i++) {
        updatePosHold(0);
    }
    EXPECT_NEAR(autopilotGetYawRate(), 0.0f, 0.1f);

    autopilotSetYawTarget(0.0f);
    flightModeFlags = GPS_RESCUE_MODE;
    updatePosHold(0);
    EXPECT_NEAR(autopilotGetYawRate(), 0.0f, 0.1f);

    autopilotSetYawTarget(235.0f);
    for (int i = 0; i < SETTLE_ITERATIONS; i++) {
        updatePosHold(0);
    }
    EXPECT_LT(autopilotGetYawRate(), -1.0f);
}

// TASK_POSHOLD runs at the flow sensor's rate, which is not POSHOLD_TASK_RATE_HZ,
// so the braking phase has to give up after a fixed wall-clock time at whatever
// rate the loop is running. Keep this in step with BRAKING_TIMEOUT_S in
// autopilot_multirotor.c; the point of the tests is rate-independence, not the
// particular value.
static const float EXPECTED_BRAKING_TIMEOUT_S = 1.2f;

static int loopsUntilBrakingEnds(int taskRateHz)
{
    simulatedTaskRateHz = taskRateHz;
    initAndSettleAt(0, 0, 0);
    debugMode = DEBUG_AUTOPILOT_STOP;

    // Release the sticks while moving East fast enough to brake, and hold that
    // speed so braking can only end on the timeout.
    setSticksActiveStatus(true);
    testEstimate.velocity.x = 40.0f;
    runIterations(50);
    setSticksActiveStatus(false);

    int loops = 0;
    for (int i = 0; i < 10 * taskRateHz; i++) {
        testEstimate.velocity.x = 40.0f;
        positionControl();
        loops++;
        if (debug[6] == BRAKING_STATUS_HELD) {
            break;
        }
    }
    debugMode = DEBUG_NONE;
    return loops;
}

TEST_F(PosHoldTest, BrakingTimeoutIsWallClockAtTheNominalTaskRate)
{
    const int loops = loopsUntilBrakingEnds(100);
    EXPECT_NEAR(loops / 100.0f, EXPECTED_BRAKING_TIMEOUT_S, 0.03f);
}

TEST_F(PosHoldTest, BrakingTimeoutIsWallClockAtHalfTheNominalTaskRate)
{
    const int loops = loopsUntilBrakingEnds(50);
    EXPECT_NEAR(loops / 50.0f, EXPECTED_BRAKING_TIMEOUT_S, 0.06f);
}

// The target-velocity feedforward is a rate of change, so the same commanded
// acceleration must produce the same F contribution whatever the loop interval.
// F also carries Kd * targetVelocity, which is rate-independent by construction;
// running to the same final target velocity with and without acceleration
// isolates the acceleration part.
static float navFeedforwardAtRate(int taskRateHz, float accelCmSS)
{
    simulatedTaskRateHz = taskRateHz;
    initAndSettleAt(0, 0, 0);
    debugMode = DEBUG_AUTOPILOT_PID;   // slot 6 is F * 10 on the East axis, before smoothing

    // Nav with an active command anchors to a target position, which keeps the
    // velocity-buildup clamp (an anchor-off-only feature) out of the way.
    mockNavHasActiveTarget = true;
    mockNavCommand.active = true;
    mockNavCommand.targetPosEfM = (vector3_t){{ 0.0f, 0.0f, 0.0f }};

    const float finalVel = 200.0f;
    const float dt = 1.0f / taskRateHz;
    for (int i = 0; i < taskRateHz; i++) {
        // Ramp at accelCmSS, then sit at finalVel: both rates reach the same
        // target velocity, so only the acceleration term can differ.
        const float ramping = accelCmSS * dt * (i + 1);
        mockTargetVelCmS = (vector3_t){{ (accelCmSS > 0.0f) ? ramping : finalVel, 0.0f, 0.0f }};
        positionControl();
    }
    const float f = debug[6] / 10.0f;
    debugMode = DEBUG_NONE;
    return f;
}

TEST_F(PosHoldTest, FeedforwardIsIndependentOfTaskRate)
{
    // At each rate: F while accelerating to 200 cm/s, minus F holding 200 cm/s.
    const float accel100 = navFeedforwardAtRate(100, 200.0f) - navFeedforwardAtRate(100, 0.0f);
    const float accel50 = navFeedforwardAtRate(50, 200.0f) - navFeedforwardAtRate(50, 0.0f);

    // 200 cm/s^2 * positionF 30 * XY_F_SCALE 0.0001 = 0.6 deg, at any rate.
    EXPECT_NEAR(accel100, 0.6f, 0.1f);
    EXPECT_NEAR(accel50, accel100, 0.1f);
}

TEST_F(PosHoldTest, ReleasingSticksBrakesThenHolds)
{
    initAndSettleAt(0, 0, 0);

    // Cruise East, stick centered, moving at 120 cm/s.
    setSticksActiveStatus(true);
    simulatedStickRoll = 0.0f;
    testEstimate.velocity.x = 120.0f;
    runIterations(SETTLE_ITERATIONS);
    EXPECT_LT(autopilotAngle[AI_ROLL], 0.0f);          // damping opposes the drift
    EXPECT_NEAR(autopilotAngle[AI_PITCH], 0.0f, 0.01f);

    // Release: decay velocity toward zero while advancing position, as a real brake would.
    setSticksActiveStatus(false);
    for (int i = 0; i < 600; i++) {
        testEstimate.velocity.x *= 0.96f;
        testEstimate.position.x += testEstimate.velocity.x * 0.01f;
        positionControl();
    }

    // Stop captured: output settles back to level once the craft has stopped.
    EXPECT_NEAR(autopilotAngle[AI_ROLL],  0.0f, 0.5f);
    EXPECT_NEAR(autopilotAngle[AI_PITCH], 0.0f, 0.1f);
}

// -- GPS-like scenario: large displacement, position + velocity --

TEST_F(PosHoldTest, GpsScenarioDriftAndReturn)
{
    initAndSettleAt(0, 0, 0);

    testEstimate.position.x = 300.0f;
    testEstimate.velocity.x = 50.0f;
    runIterations(SETTLE_ITERATIONS);

    const float rollDrifting = autopilotAngle[AI_ROLL];
    EXPECT_NE(rollDrifting, 0.0f);

    testEstimate.position.x = 50.0f;
    testEstimate.velocity.x = -30.0f;
    runIterations(SETTLE_ITERATIONS);

    const float rollReturning = autopilotAngle[AI_ROLL];

    EXPECT_LT(fabsf(rollReturning), fabsf(rollDrifting));
}

// -- Optical flow scenario: small displacement, velocity-dominated --

TEST_F(PosHoldTest, OpticalFlowScenarioVelocityDamping)
{
    initAndSettleAt(0, 0, 0);

    testEstimate.position.x = 20.0f;
    testEstimate.velocity.x = 30.0f;
    runIterations(SETTLE_ITERATIONS);

    EXPECT_NE(autopilotAngle[AI_ROLL], 0.0f);

    testEstimate.velocity.x = 0.0f;
    runIterations(SETTLE_ITERATIONS);

    const float rollStationary = autopilotAngle[AI_ROLL];
    EXPECT_NE(rollStationary, 0.0f);
}

// -- Angle limiting --

TEST_F(PosHoldTest, OutputIsLimitedToMaxAngle)
{
    initAndSettleAt(0, 0, 0);

    testEstimate.position.x = 800.0f;
    testEstimate.velocity.x = 200.0f;
    runIterations(SETTLE_ITERATIONS);

    const float mag = sqrtf(autopilotAngle[AI_ROLL] * autopilotAngle[AI_ROLL] +
                            autopilotAngle[AI_PITCH] * autopilotAngle[AI_PITCH]);
    EXPECT_LE(mag, 30.0f + 1.0f);
}

// -- Combined diagonal displacement --

TEST_F(PosHoldTest, DiagonalDisplacementProducesBothAxes)
{
    initAndSettleAt(0, 0, 0);

    testEstimate.position.x = 100.0f;
    testEstimate.position.y = 100.0f;
    runIterations(SETTLE_ITERATIONS);

    EXPECT_NE(autopilotAngle[AI_ROLL], 0.0f);
    EXPECT_NE(autopilotAngle[AI_PITCH], 0.0f);

    EXPECT_NEAR(fabsf(autopilotAngle[AI_ROLL]),
                fabsf(autopilotAngle[AI_PITCH]), 1.0f);
}

// -- Mission yaw control --

class AutopilotYawTest : public PosHoldTest {
protected:
    void engageNavLeg(uint8_t yawMode) {
        initAndSettleAt(0, 0, 0);

        autopilotConfig_t *cfg = autopilotConfigMutable();
        cfg->yawMode = yawMode;
        cfg->yawP = 50;                // 0.5 deg/s per deg of heading error
        cfg->maxYawRate = 30;
        cfg->minForwardVelocity = 100; // 1 m/s

        mockNavHasActiveTarget = true;
        mockNavCommand.active = true;
        mockNavCommand.acceptanceRadiusM = 5.0f;
        flightModeFlags |= AUTOPILOT_MODE;
        // AUTOPILOT_MODE is only ever enabled while armed (core.c), and the yaw
        // controller stands down when disarmed, so the fixture has to model that.
        armingFlags = ARMED;
    }

    // Enough iterations at 100 Hz for the 1 s engage attenuator to saturate.
    void settleYaw() { runIterations(SETTLE_ITERATIONS); }

    // Holding the heading it engaged on: no rate while the nose is there, and a
    // rate back toward it once the nose is pushed 20 deg right.
    void expectHoldsHeading() {
        settleYaw();
        EXPECT_TRUE(autopilotYawControlActive());
        EXPECT_NEAR(autopilotGetYawRate(), 0.0f, 0.1f);

        attitude.values.yaw += 200;
        settleYaw();
        EXPECT_GT(autopilotGetYawRate(), 0.0f);
    }
};

TEST_F(AutopilotYawTest, InactiveWithoutAutopilotMode)
{
    engageNavLeg(YAW_MODE_VELOCITY);
    flightModeFlags = 0;
    testEstimate.velocity.x = 300.0f; // moving east, well above min speed

    settleYaw();
    EXPECT_FALSE(autopilotYawControlActive());
    EXPECT_FLOAT_EQ(autopilotGetYawRate(), 0.0f);
}

TEST_F(AutopilotYawTest, FixedModeHoldsHeading)
{
    engageNavLeg(YAW_MODE_FIXED);
    testEstimate.velocity.x = 300.0f;

    expectHoldsHeading();
}

TEST_F(AutopilotYawTest, HoldsHeadingWithoutNavTarget)
{
    engageNavLeg(YAW_MODE_VELOCITY);
    mockNavHasActiveTarget = false;
    testEstimate.velocity.x = 300.0f;

    expectHoldsHeading();
}

TEST_F(AutopilotYawTest, VelocityModeYawsTowardCourse)
{
    engageNavLeg(YAW_MODE_VELOCITY);
    // Heading north, flying east: a right turn is a negative (CCW-positive
    // convention) yaw rate, clamped at the max rate.
    testEstimate.velocity.x = 300.0f;

    settleYaw();
    EXPECT_TRUE(autopilotYawControlActive());
    EXPECT_NEAR(autopilotGetYawRate(), -30.0f, 0.1f);

    // Flying west instead: yaw the other way.
    testEstimate.velocity.x = -300.0f;
    settleYaw();
    EXPECT_NEAR(autopilotGetYawRate(), 30.0f, 0.1f);
}

TEST_F(AutopilotYawTest, VelocityModeHoldsHeadingBelowMinSpeed)
{
    engageNavLeg(YAW_MODE_VELOCITY);
    testEstimate.velocity.x = 50.0f; // below the 100 cm/s course gate

    expectHoldsHeading();
}

TEST_F(AutopilotYawTest, VelocityModeProportionalBelowClamp)
{
    engageNavLeg(YAW_MODE_VELOCITY);
    // Heading east already (900 decidegrees), flying east-north-east:
    // small negative error yaws gently left, unclamped.
    attitude.values.yaw = 900;
    testEstimate.velocity.x = 300.0f;
    testEstimate.velocity.y = 120.0f; // course ~68 deg: a ~22 deg left turn -> ~+11 deg/s

    settleYaw();
    EXPECT_TRUE(autopilotYawControlActive());
    EXPECT_NEAR(autopilotGetYawRate(), 30.0f, 1.0f);
}

TEST_F(AutopilotYawTest, BearingModeYawsTowardTarget)
{
    engageNavLeg(YAW_MODE_BEARING);
    mockNavCommand.targetPosEfM.v[0] = 50.0f; // 50 m east: a right turn from north

    settleYaw();
    EXPECT_TRUE(autopilotYawControlActive());
    EXPECT_NEAR(autopilotGetYawRate(), -30.0f, 0.1f);
}

TEST_F(AutopilotYawTest, BearingModeOnACarrotSteersAlongItsVelocity)
{
    // A carrot rides with the craft: the bearing to it is whatever the last few decimetres of
    // position scatter say. What it is being flown along is the bearing.
    engageNavLeg(YAW_MODE_BEARING);
    mockNavCommand.acceptanceRadiusM = -1.0f;         // a carrot never arrives
    mockNavCommand.velocityFfValid = true;
    mockNavCommand.targetPosEfM.v[0] = -0.3f;         // 30 cm west of the craft
    mockNavCommand.velocityFfEfMps = (vector2_t){{ 4.0f, 0.0f }};   // flown east

    settleYaw();
    EXPECT_TRUE(autopilotYawControlActive());
    EXPECT_NEAR(autopilotGetYawRate(), -30.0f, 0.1f);  // a right turn, toward east

    mockNavCommand.velocityFfEfMps = (vector2_t){{ 0.2f, 0.0f }};   // too slow to have a direction
    expectHoldsHeading();
}

TEST_F(AutopilotYawTest, BearingModeHoldsHeadingInsideAcceptanceRadius)
{
    engageNavLeg(YAW_MODE_BEARING);
    mockNavCommand.targetPosEfM.v[0] = 3.0f; // inside the 5 m radius

    expectHoldsHeading();
}

TEST_F(AutopilotYawTest, HeldHeadingSurvivesLosingTheCourse)
{
    engageNavLeg(YAW_MODE_VELOCITY);
    attitude.values.yaw = 900;        // nose east
    testEstimate.velocity.x = 300.0f; // flying east: on course
    settleYaw();
    EXPECT_NEAR(autopilotGetYawRate(), 0.0f, 0.1f);

    // Slowing below the course gate hands the nose to the hold, which keeps it
    // east rather than letting it wander.
    testEstimate.velocity.x = 0.0f;
    runIterations(1);
    attitude.values.yaw = 1100;
    settleYaw();
    EXPECT_TRUE(autopilotYawControlActive());
    EXPECT_GT(autopilotGetYawRate(), 0.0f);
}

TEST_F(AutopilotYawTest, HybridFallsBackToBearingWhenSlow)
{
    engageNavLeg(YAW_MODE_HYBRID);
    mockNavCommand.targetPosEfM.v[0] = 50.0f;
    testEstimate.velocity.x = 50.0f; // too slow for a course heading

    settleYaw();
    EXPECT_TRUE(autopilotYawControlActive());
    EXPECT_NEAR(autopilotGetYawRate(), -30.0f, 0.1f);
}

TEST_F(AutopilotYawTest, MissionYawRateCapApplies)
{
    engageNavLeg(YAW_MODE_VELOCITY);
    testEstimate.velocity.x = 300.0f;
    autopilotSetYawRateLimit(10.0f);

    settleYaw();
    EXPECT_NEAR(autopilotGetYawRate(), -10.0f, 0.1f);

    autopilotSetYawRateLimit(0.0f); // no cap: back to ap_max_yaw_rate
    settleYaw();
    EXPECT_NEAR(autopilotGetYawRate(), -30.0f, 0.1f);
}

TEST_F(AutopilotYawTest, EngageRampsRateIn)
{
    engageNavLeg(YAW_MODE_VELOCITY);
    testEstimate.velocity.x = 300.0f;

// A tenth of the 1 s ramp: 90 deg error * 1.8 Kp * 0.1 = 16.2 deg/s.
    runIterations(10);
    EXPECT_TRUE(autopilotYawControlActive());
    EXPECT_NEAR(autopilotGetYawRate(), -16.2f, 1.0f);
}

// -- Nav mode --
// The unified controller flies nav by anchoring position to positionNav's
// carrot (targetPosEfM) with the commanded velocity as feedforward; a bounded
// nav position error stops the speed-proportional carrot lead running away.

class NavModeTest : public PosHoldTest {
protected:
    void engageNav(uint8_t positionD, uint8_t positionP, uint8_t positionA,
                            uint8_t velocityDragCoeff, uint8_t velocityBuildupMaxPitch,
                            uint8_t maxAngle = 45)
    {
        initAndSettleAt(0, 0, 0);

        autopilotConfig_t *cfg = autopilotConfigMutable();
        cfg->maxAngle = maxAngle;
        cfg->positionCutoff = 30;
        cfg->positionD = positionD;
        cfg->positionP = positionP;
        cfg->positionA = positionA;
        cfg->velocityDragCoeff = velocityDragCoeff;
        cfg->velocityBuildupMaxPitch = velocityBuildupMaxPitch;
        autopilotInit();

        mockNavHasActiveTarget = true;
        mockNavCommand.active = true;
    }

    // Place the nav carrot (metres, ENU) that the controller position-anchors to.
    void setNavCarrot(float eastM, float northM)
    {
        mockNavCommand.targetPosEfM.v[0] = eastM;  // ENU_E
        mockNavCommand.targetPosEfM.v[1] = northM; // ENU_N
    }

    void setTargetVelocityNorth(float cmS)
    {
        mockTargetVelCmS = (vector3_t){{0.0f, cmS, 0.0f}};
    }

    // Status slot 7 carries the apStatusFlags bitfield: bit 0 = nav active,
    // bit 1 = anchor off. Anchored = nav active without anchor-off; velocity
    // mode = nav active with anchor-off.
    enum { NAV_STATUS_ANCHORED = (1 << 0), NAV_STATUS_VELOCITY = (1 << 0) | (1 << 1) };

    // Mask to the two nav-relevant bits (nav active, anchor off) so the
    // comparison is exact regardless of what other operational bits are set.
    int navStatus()
    {
        debugMode = DEBUG_AUTOPILOT_PID;
        runIterations(1);
        const int status = debug[7] & ((1 << 0) | (1 << 1));
        debugMode = DEBUG_NONE;
        return status;
    }

    // DEBUG_POSITION_NAV slot 7 carries bit 0 = anchor off, bit 1 = buildup clamped.
    bool buildupClampEngaged()
    {
        debugMode = DEBUG_POSITION_NAV;
        runIterations(1);
        const bool clamped = (debug[7] & (1 << 1)) != 0;
        debugMode = DEBUG_NONE;
        return clamped;
    }
};

TEST_F(NavModeTest, NavAnchorsToCarrotAhead)
{
    // Carrot 3 m north, inside the anchor range: the position anchor produces a
    // lean toward the carrot (pitch), with negligible roll.
    engageNav(30, 30, 0, 0, 30, 45);
    setNavCarrot(0.0f, 3.0f);
    setTargetVelocityNorth(0.0f);

    runIterations(SETTLE_ITERATIONS);

    EXPECT_GT(fabsf(autopilotAngle[AI_PITCH]), 5.0f);
    EXPECT_LT(fabsf(autopilotAngle[AI_ROLL]), 2.0f);
}

TEST_F(NavModeTest, NavBeyondAnchorRangeFliesTheCommandedVelocity)
{
    // Out on a leg the position error is large by construction, so anchoring to
    // it would only saturate P into a fixed tilt bias on top of the velocity
    // feedforward. Beyond the anchor range the commanded velocity is the
    // authority: a distant carrot with no commanded velocity must not lean.
    engageNav(30, 30, 0, 0, 30, 45);
    setNavCarrot(0.0f, 50.0f);
    setTargetVelocityNorth(0.0f);

    runIterations(SETTLE_ITERATIONS);

    EXPECT_LT(fabsf(autopilotAngle[AI_PITCH]), 2.0f);
    EXPECT_LT(fabsf(autopilotAngle[AI_ROLL]), 2.0f);
}

TEST_F(NavModeTest, NavBeyondAnchorRangeTracksANonZeroCommandedVelocity)
{
    // The other half of the contract: out there the commanded velocity holds
    // the authority, not the carrot. Carrot far to the north but the command
    // pointing south, so the two disagree and the lean has to follow the
    // command.
    engageNav(30, 30, 0, 0, 30, 45);
    setNavCarrot(0.0f, 50.0f);
    testEstimate.velocity.y = 0.0f;

    setTargetVelocityNorth(300.0f);
    runIterations(SETTLE_ITERATIONS);
    const float pitchNorth = autopilotAngle[AI_PITCH];

    setTargetVelocityNorth(-300.0f);
    runIterations(SETTLE_ITERATIONS * 4);
    const float pitchSouth = autopilotAngle[AI_PITCH];

    EXPECT_EQ(NAV_STATUS_VELOCITY, navStatus());
    EXPECT_GT(fabsf(pitchNorth), 5.0f);
    EXPECT_GT(fabsf(pitchSouth), 5.0f);
    EXPECT_LT(pitchNorth * pitchSouth, 0.0f);
    EXPECT_LT(fabsf(autopilotAngle[AI_ROLL]), 2.0f);
}

TEST_F(NavModeTest, NavBrakingIsNotLimitedByTheBuildupClamp)
{
    // A rescue triggered mid-dash: carrot far behind the craft, the command pointing home, and the
    // craft still travelling the other way at 17 m/s. The buildup clamp exists to stop the pitch
    // slamming while speed is being built, and the drive it clamps is the whole of the braking
    // authority, so out here it has to stand aside or the craft coasts on past its own fence.
    engageNav(30, 30, 30, 50, 8, 50);
    setNavCarrot(0.0f, 50.0f);
    testEstimate.velocity.y = 1700.0f;
    setTargetVelocityNorth(-300.0f);

    runIterations(SETTLE_ITERATIONS);

    EXPECT_EQ(NAV_STATUS_VELOCITY, navStatus());
    EXPECT_LT(autopilotAngle[AI_PITCH], -20.0f);   // leaned back hard on the brake, not capped at 8
    EXPECT_FALSE(buildupClampEngaged());
}

TEST_F(NavModeTest, NavBuildupClampStillHoldsWhileAccelerating)
{
    // The other side of the gate: same geometry, but the command now agrees with the direction of
    // travel, so the drive is building speed up rather than shedding it and the clamp still owns it.
    engageNav(30, 30, 30, 50, 8, 50);
    setNavCarrot(0.0f, 50.0f);
    testEstimate.velocity.y = 100.0f;
    setTargetVelocityNorth(1500.0f);

    runIterations(5);

    EXPECT_TRUE(buildupClampEngaged());
}

TEST_F(NavModeTest, NavFeedforwardTargetIsAnchoredAtAnyRange)
{
    // A carrot flown at its stated velocity is the position reference itself. Pushed 20 m off the
    // line, the craft must still be pulled back onto it: out of anchor range with nothing but the
    // velocity to fly, it would carry on along the leg 20 m off it for good.
    engageNav(30, 30, 0, 0, 30, 45);
    mockNavCommand.velocityFfValid = true;
    setNavCarrot(20.0f, 0.0f);                          // line 20 m east
    setTargetVelocityNorth(300.0f);
    testEstimate.velocity.y = 300.0f;

    EXPECT_EQ(NAV_STATUS_ANCHORED, navStatus());
    runIterations(SETTLE_ITERATIONS);
    EXPECT_GT(autopilotAngle[AI_ROLL], 5.0f);           // rolling east, back toward the line
}

// Fly the craft straight at a fixed target 12 m north at the commanded 2 m/s, exactly as commanded,
// and report the largest cycle-to-cycle pitch change once under way, and the largest pitch inside the
// anchor range.
struct NavApproach { float maxPitchStepDeg; float maxPitchInsideDeg; };

static NavApproach flyStraightAtAFixedTarget(void)
{
    mockNavCommand.sequence++;
    mockNavCommand.fixedTarget = true;
    mockNavCommand.targetPosEfM.v[1] = 12.0f;
    const float speedCmS = 200.0f;
    mockTargetVelCmS = (vector3_t){{ 0.0f, speedCmS, 0.0f }};
    testEstimate.velocity.y = speedCmS;

    NavApproach result = { 0.0f, 0.0f };
    float previousPitch = 0.0f;
    while (testEstimate.position.y < 1150.0f) {
        testEstimate.position.y += speedCmS / simulatedTaskRateHz;
        runIterations(1);
        if (testEstimate.position.y > 300.0f) {   // clear of the start-up transient
            result.maxPitchStepDeg = fmaxf(result.maxPitchStepDeg, fabsf(autopilotAngle[AI_PITCH] - previousPitch));
        }
        if (testEstimate.position.y > 1200.0f - 500.0f) {
            result.maxPitchInsideDeg = fmaxf(result.maxPitchInsideDeg, fabsf(autopilotAngle[AI_PITCH]));
        }
        previousPitch = autopilotAngle[AI_PITCH];
    }
    return result;
}

TEST_F(NavModeTest, NavFixedTargetIsAcquiredWithoutAPositionStep)
{
    // Flown in from 12 m out through the 5 m anchor range, exactly as commanded: P never steps.
    engageNav(30, 30, 0, 0, 30, 45);
    const NavApproach point = flyStraightAtAFixedTarget();
    EXPECT_LT(point.maxPitchStepDeg, 0.5f);
    // Flying exactly what was commanded, there is nothing for the controller to add inside 5 m.
    EXPECT_LT(point.maxPitchInsideDeg, 1.0f);
}

TEST_F(NavModeTest, NavFixedTargetReferenceStopsAtTheTarget)
{
    // The reference walks onto the target at the commanded speed and no further, so a craft that
    // lags is drawn onto the target, not past it.
    engageNav(30, 30, 0, 0, 30, 45);
    mockNavCommand.fixedTarget = true;
    mockNavCommand.targetPosEfM.v[1] = 1.0f;   // 1 m north
    mockTargetVelCmS = (vector3_t){{ 0.0f, 100.0f, 0.0f }};

    runIterations(300);   // 3 s at 1 m/s: the reference would be 3 m out if it did not stop

    // The lean left once nothing is commanded is P on the metre to the target alone,
    // 30 * 0.004 deg/cm * 100 cm.
    mockTargetVelCmS = (vector3_t){{ 0.0f, 0.0f, 0.0f }};
    runIterations(100);
    EXPECT_NEAR(autopilotAngle[AI_PITCH], 12.0f, 0.5f);
}

TEST_F(NavModeTest, NavFixedTargetPicksUpThePositionErrorItInherits)
{
    // Handed over from a leg that had built up a position error (here the velocity integral of a
    // craft that could not keep up): P carries straight on rather than resetting to the new target.
    engageNav(30, 30, 0, 0, 30, 45);
    setNavCarrot(0.0f, 50.0f);
    setTargetVelocityNorth(150.0f);
    runIterations(50);
    ASSERT_EQ(NAV_STATUS_VELOCITY, navStatus());
    const float before = autopilotAngle[AI_PITCH];

    mockNavCommand.sequence++;
    mockNavCommand.fixedTarget = true;
    setNavCarrot(0.0f, 7.0f);
    setTargetVelocityNorth(150.0f);
    runIterations(1);
    EXPECT_NEAR(autopilotAngle[AI_PITCH], before, 1.0f);
}

TEST_F(NavModeTest, NavFixedTargetReacquiresAfterASensorDropout)
{
    // Blind for a while, the craft drifted off the reference it was walking. The re-anchor that
    // follows a dropout exists so it does not lurch back to where it was: the approach resumes from
    // where the craft is now.
    engageNav(30, 30, 0, 0, 30, 45);
    mockNavCommand.fixedTarget = true;
    mockNavCommand.targetPosEfM.v[1] = 12.0f;
    mockTargetVelCmS = (vector3_t){{ 0.0f, 100.0f, 0.0f }};
    testEstimate.velocity.y = 100.0f;
    while (testEstimate.position.y < 300.0f) {
        testEstimate.position.y += 1.0f;
        runIterations(1);
    }

    testEstimate.position.x += 200.0f;   // 2 m east and 2 m further north while blind
    testEstimate.position.y += 200.0f;
    positionControlReanchor();
    runIterations(1);
    EXPECT_NEAR(autopilotAngle[AI_ROLL], 0.0f, 2.0f);
    EXPECT_NEAR(autopilotAngle[AI_PITCH], 0.0f, 2.0f);
}

TEST_F(NavModeTest, NavFeedforwardPickedUpMidFlightDoesNotBrake)
{
    // A carrot anchored on a craft already flying 6 m/s along the leg states that velocity from the
    // first cycle. The feedforward must stand there from the first cycle too: climbing out of a
    // reset filter while the damping acts on the measured speed at once is a max-angle brake pulse.
    engageNav(30, 30, 0, 50, 8, 50);
    mockNavCommand.velocityFfValid = true;
    mockNavCommand.velocityFromCraft = true;
    testEstimate.velocity.y = 600.0f;
    setTargetVelocityNorth(600.0f);
    float lowestPitch = 90.0f;
    for (int i = 0; i < 30; i++) {
        setNavCarrot(0.0f, testEstimate.position.y * 0.01f);
        runIterations(1);
        lowestPitch = fminf(lowestPitch, autopilotAngle[AI_PITCH]);
        testEstimate.position.y += 6.0f;
    }
    EXPECT_GT(lowestPitch, -2.0f);
}

TEST_F(NavModeTest, NavFixedTargetPickedUpMidFlightDoesNotBrake)
{
    // A point leg engaged on a craft flying 6 m/s toward it starts its commanded velocity there, and
    // the feedforward must stand there from the first cycle too, as it does for a carrot.
    engageNav(30, 30, 0, 50, 8, 50);
    mockNavCommand.fixedTarget = true;
    mockNavCommand.velocityFromCraft = true;
    mockNavCommand.targetPosEfM.v[1] = 100.0f;
    testEstimate.velocity.y = 600.0f;
    setTargetVelocityNorth(600.0f);
    float lowestPitch = 90.0f;
    for (int i = 0; i < 30; i++) {
        runIterations(1);
        lowestPitch = fminf(lowestPitch, autopilotAngle[AI_PITCH]);
        testEstimate.position.y += 6.0f;
    }
    EXPECT_GT(lowestPitch, -2.0f);
}

TEST_F(NavModeTest, NavFixedTargetReferenceHoldsShortOfTheTargetWithNothingCommanded)
{
    // The rescue's descent inside its still radius commands nothing and must not be drawn the last
    // metre onto home: with no velocity to walk at, the reference stays where it is.
    engageNav(30, 30, 0, 0, 30, 45);
    mockNavCommand.fixedTarget = true;
    mockNavCommand.targetPosEfM.v[1] = 1.0f;
    mockTargetVelCmS = (vector3_t){{ 0.0f, 0.0f, 0.0f }};
    runIterations(100);
    EXPECT_NEAR(autopilotAngle[AI_PITCH], 0.0f, 0.5f);
    EXPECT_NEAR(autopilotAngle[AI_ROLL], 0.0f, 0.5f);
}

TEST_F(NavModeTest, NavFeedforwardPickedUpAfterAPitchForwardDoesNotBrake)
{
    // The rescue's return leg set off from the heading-recovery pitch-forward, which flew with nav
    // standing aside: nav starts again there, so its feedforward stands from the first cycle too.
    engageNav(30, 30, 0, 50, 8, 50);
    mockNavCommand.velocityFfValid = true;
    runIterations(10);
    pitchForwardOverride(true);
    testEstimate.velocity.y = 600.0f;
    runIterations(50);
    pitchForwardOverride(false);
    mockNavCommand.sequence++;
    mockNavCommand.velocityFromCraft = true;
    setTargetVelocityNorth(600.0f);
    float lowestPitch = 90.0f;
    for (int i = 0; i < 30; i++) {
        setNavCarrot(0.0f, testEstimate.position.y * 0.01f);
        runIterations(1);
        lowestPitch = fminf(lowestPitch, autopilotAngle[AI_PITCH]);
        testEstimate.position.y += 6.0f;
    }
    EXPECT_GT(lowestPitch, -2.0f);
}

TEST_F(NavModeTest, NavReTargetedMidFlightBrakesFromTheFirstCycle)
{
    // Flying a carrot at 7 m/s, the command is replaced mid-flight (a geofence return, a rescue
    // staged over the mission) by one started from the craft's motion that states no velocity and
    // holds where the craft comes to rest. The feedforward of the command it replaced must
    // not carry over and point the craft on at that hold while the damping brakes.
    engageNav(30, 30, 30, 50, 8, 50);
    mockNavCommand.velocityFfValid = true;
    testEstimate.velocity.y = 700.0f;
    setTargetVelocityNorth(700.0f);
    for (int i = 0; i < 100; i++) {
        setNavCarrot(0.0f, testEstimate.position.y * 0.01f);
        runIterations(1);
        testEstimate.position.y += 7.0f;
    }

    mockNavCommand.sequence++;
    mockNavCommand.velocityFromCraft = true;
    setNavCarrot(0.0f, testEstimate.position.y * 0.01f + 3.4f);
    setTargetVelocityNorth(0.0f);
    float highestPitch = -90.0f;
    for (int i = 0; i < 5; i++) {
        runIterations(1);
        highestPitch = fmaxf(highestPitch, autopilotAngle[AI_PITCH]);
        testEstimate.position.y += 7.0f;
    }
    EXPECT_LT(highestPitch, -40.0f);
}

TEST_F(NavModeTest, NavCommandsLeanLimitBoundsItsBrake)
{
    // A command stating a gentler lean than ap_max_angle brakes at that, and one stating none at the
    // whole of ap_max_angle.
    engageNav(30, 30, 30, 50, 8, 50);
    mockNavCommand.velocityFfValid = true;
    mockNavCommand.maxAngleDeg = 35.0f;
    testEstimate.velocity.y = 700.0f;
    setNavCarrot(0.0f, 0.0f);
    setTargetVelocityNorth(0.0f);
    runIterations(1);
    EXPECT_NEAR(autopilotAngle[AI_PITCH], -35.0f, 0.01f);

    mockNavCommand.maxAngleDeg = 0.0f;
    runIterations(1);
    EXPECT_NEAR(autopilotAngle[AI_PITCH], -50.0f, 0.01f);
}

TEST_F(NavModeTest, NavAnchorDoesNotCarryAcrossACommandChange)
{
    // A waypoint transition installs the successor before the controller runs
    // again. An anchored predecessor must not hand its state on, or a successor
    // sitting between the acquire and release thresholds anchors without ever
    // satisfying the acquire range.
    engageNav(30, 30, 0, 0, 30, 45);
    setNavCarrot(0.0f, 3.0f);
    setTargetVelocityNorth(0.0f);
    runIterations(SETTLE_ITERATIONS);
    ASSERT_EQ(NAV_STATUS_ANCHORED, navStatus());

    mockNavCommand.sequence++;                          // successor installed
    setNavCarrot(0.0f, 5.2f);                           // inside release, outside acquire
    runIterations(SETTLE_ITERATIONS);

    EXPECT_EQ(NAV_STATUS_VELOCITY, navStatus());
}

TEST_F(NavModeTest, NavPositionErrorIsBounded)
{
    // NAV_ERROR_DISTANCE_LIMIT still bounds the position error while anchored,
    // so two carrots beyond the bound produce the same (clamped) lean rather
    // than an ever-growing one. Anchor close first: hysteresis then holds the
    // anchor out past the 5 m clamp, which is where the bound does its work.
    engageNav(30, 30, 0, 0, 30, 45);
    setTargetVelocityNorth(0.0f);

    setNavCarrot(0.0f, 3.0f);
    runIterations(SETTLE_ITERATIONS);

    setNavCarrot(0.0f, 6.0f);
    runIterations(SETTLE_ITERATIONS);
    const float pitchNear = autopilotAngle[AI_PITCH];

    setNavCarrot(0.0f, 7.0f);
    runIterations(SETTLE_ITERATIONS);
    const float pitchFar = autopilotAngle[AI_PITCH];

    EXPECT_NEAR(pitchFar, pitchNear, 0.5f);
}

TEST_F(NavModeTest, NavVelocityFeedforward)
{
    // Carrot coincident with the craft (zero position error), so the lean comes
    // purely from the target-velocity feedforward (F = targetVel * Kd).
    engageNav(30, 30, 0, 0, 30, 45);
    setNavCarrot(0.0f, 0.0f);
    setTargetVelocityNorth(300.0f);
    testEstimate.velocity.y = 0.0f;

    runIterations(SETTLE_ITERATIONS);

    EXPECT_GT(fabsf(autopilotAngle[AI_PITCH]), 5.0f);
    EXPECT_LT(fabsf(autopilotAngle[AI_ROLL]), 2.0f);
}

TEST_F(NavModeTest, NavForcesIntegralZero)
{
    // Nav runs the I_ZERO policy: with a fixed carrot error the output is carried
    // by P alone and must not creep upward over time from an accumulating
    // integral (which is what a settled position hold would do).
    engageNav(30, 30, 0, 0, 30, 45);
    setNavCarrot(0.0f, 3.0f); // 3 m north, inside the nav error bound
    setTargetVelocityNorth(0.0f);

    runIterations(30);
    const float pitchEarly = autopilotAngle[AI_PITCH];
    runIterations(200);
    const float pitchLater = autopilotAngle[AI_PITCH];

    EXPECT_NEAR(pitchLater, pitchEarly, 0.5f);
}

TEST_F(NavModeTest, ResetOnNavReentry)
{
    engageNav(30, 50, 0, 0, 30, 45);
    setTargetVelocityNorth(150.0f); // stays inside the relax gate throughout: the integral builds every cycle

    runIterations(150);
    const float pitchBeforeReentry = autopilotAngle[AI_PITCH];

    mockNavHasActiveTarget = false;
    positionControl(); // one cycle of pos-hold fallback

    mockNavHasActiveTarget = true;
    positionControl(); // nav re-entry: initNavMode() resets the velocity integral

    EXPECT_LT(fabsf(autopilotAngle[AI_PITCH]), fabsf(pitchBeforeReentry) * 0.5f);
}

TEST_F(NavModeTest, PositionControlResetIsDeterministic)
{
    const int cycles = 50;
    float baselineRoll[cycles];
    float baselinePitch[cycles];

    initAndSettleAt(0, 0, 0);
    autopilotInit();
    testEstimate.position.x = 100.0f;
    for (int i = 0; i < cycles; i++) {
        positionControl();
        baselineRoll[i] = autopilotAngle[AI_ROLL];
        baselinePitch[i] = autopilotAngle[AI_PITCH];
    }

    initAndSettleAt(0, 0, 0);
    autopilotInit();
    testEstimate.position.x = 100.0f;
    for (int i = 0; i < cycles; i++) {
        positionControl();
        EXPECT_FLOAT_EQ(autopilotAngle[AI_ROLL], baselineRoll[i]);
        EXPECT_FLOAT_EQ(autopilotAngle[AI_PITCH], baselinePitch[i]);
    }
}

// -- Yaw control handover --

// The yaw controller is refreshed by TASK_MAGHOLD/TASK_POSHOLD at ~100 Hz, while the rate
// it produces is consumed once per RX frame and the mode flags are cleared by the RX task
// in between. autopilotYawControlActive() must therefore go false with the mode rather
// than waiting for the controller's next tick — otherwise rc.c injects a stale autonomous
// yaw rate on the first frame after the pilot switches the mode off, exactly when they
// expect the stick back.
TEST_F(PosHoldTest, YawControlGoesInactiveWithTheModeNotTheNextTick)
{
    initAndSettleAt(0, 0, 0);

    // initAndSettleAt() only sets the position gains, and autopilotConfig is PG_REGISTERed
    // without defaults here, so the yaw law needs its own setup. stickDeadband must be
    // non-zero or the hold re-captures every tick, mirroring rc.c declining to inject.
    autopilotConfig_t *cfg = autopilotConfigMutable();
    cfg->yawP = 30;
    cfg->maxYawRate = 150;
    cfg->stickDeadband = 50;

    armingFlags = ARMED;
    flightModeFlags = MAG_MODE;

    // engage, capturing the current heading
    attitude.values.yaw = 900;
    updateHeadingHold(0);

    // nose pushed off the captured heading, so a correcting rate is on offer once the
    // engage ramp has opened up
    attitude.values.yaw = 1200;
    for (int i = 0; i < 10; i++) {
        updateHeadingHold(0);
    }
    ASSERT_TRUE(autopilotYawControlActive());
    ASSERT_NE(0.0f, autopilotGetYawRate());

    // pilot flicks the mode off; the controller's task has not run again yet
    flightModeFlags = 0;
    EXPECT_FALSE(autopilotYawControlActive());

    // and it stays down once the task does run
    updateHeadingHold(0);
    EXPECT_FALSE(autopilotYawControlActive());
    EXPECT_FLOAT_EQ(0.0f, autopilotGetYawRate());
}

// disarm() clears ARMED but leaves the flight mode flags set until processRxModes() next
// runs, and TASK_POSHOLD can be scheduled in that window. The yaw controller must stand
// down on the arming flag alone, or it would keep offering a rate for rc.c to inject
// while disarmed — and would resume against a heading captured on the bench.
TEST_F(PosHoldTest, YawControlStandsDownWhileDisarmedWithPosHoldStillLatched)
{
    initAndSettleAt(0, 0, 0);

    autopilotConfig_t *cfg = autopilotConfigMutable();
    cfg->yawP = 30;
    cfg->maxYawRate = 150;
    cfg->stickDeadband = 50;

    armingFlags = ARMED;
    flightModeFlags = POS_HOLD_MODE;

    attitude.values.yaw = 900;
    positionControl();
    attitude.values.yaw = 1200;
    for (int i = 0; i < 10; i++) {
        positionControl();
    }
    ASSERT_TRUE(autopilotYawControlActive());
    ASSERT_NE(0.0f, autopilotGetYawRate());

    // disarmed, but POS_HOLD_MODE has not been cleared yet
    armingFlags = 0;
    positionControl();
    EXPECT_FALSE(autopilotYawControlActive());
    EXPECT_FLOAT_EQ(0.0f, autopilotGetYawRate());

    // re-arming holds the heading it has now, not the one captured before disarm
    armingFlags = ARMED;
    attitude.values.yaw = 1800;
    positionControl();
    EXPECT_FLOAT_EQ(0.0f, autopilotGetYawRate());
}
