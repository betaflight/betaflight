/*
 * This file is part of Cleanflight.
 *
 * Cleanflight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Cleanflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Cleanflight.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdint.h>
#include <stdbool.h>
#include <limits.h>
#include <cmath>

#include "unittest_macros.h"
#include "gtest/gtest.h"
#include "build/debug.h"

bool simulatedThrottleRaised = true;
float simulatedSetpointRate[3] = { 0,0,0 };
float simulatedPrevSetpointRate[3] = { 0,0,0 };
float simulatedRcDeflection[3] = { 0,0,0 };
float simulatedMaxRcDeflectionAbs = 0;
float simulatedMixerGetRcThrottle = 0;
float simulatedThrottle = 0; // applied collective; used by adrc.c's b0 schedule
// Commanded collective - the same value sampled before the mixer adds airmode headroom. On the
// ground under airmode the two diverge (applied rises, commanded stays at zero), and adrc.c's
// liftoff gate keys on this one (ADRC-026).
float simulatedCommandedThrottle = 0;
float simulatedRcCommandDelta[3] = { 1,1,1 };
float simulatedRawSetpoint[3] = { 0,0,0 };
float simulatedMaxRate[3] = { 670,670,670 };
float simulatedFeedforward[3] = { 0,0,0 };
float simulatedMotorMixRange = 0.0f;
bool simulatedBelowLandingAltitude = false;
bool simulatedFixedWing = false;
bool simulatedAutopilotLanding = false;
float simulatedMotorOutputRms = 0.0f;
int disarmCount = 0;
bool simulatedYawSpinDetected = false;

int16_t debug[DEBUG16_VALUE_COUNT];
uint8_t debugMode;

extern "C" {
    #include "platform.h"

    #include "build/debug.h"

    #include "common/axis.h"
    #include "common/maths.h"
    #include "common/filter.h"

    #include "config/config.h"
    #include "config/config_reset.h"

    #include "drivers/sound_beeper.h"
    #include "drivers/time.h"

    #include "fc/controlrate_profile.h"
    #include "fc/core.h"
    #include "fc/rc.h"

    #include "fc/rc_controls.h"
    #include "fc/runtime_config.h"

    #include "flight/imu.h"
    #include "flight/mixer.h"
    #include "flight/pid.h"
    #include "flight/pid_init.h"
    #include "flight/position.h"

    #include "io/gps.h"

    #include "pg/autopilot.h"
    #include "pg/motor.h"
    #include "pg/pg.h"
    #include "pg/pg_ids.h"

    #include "pg/rx.h"
    #include "rx/rx.h"

    #include "sensors/gyro.h"
    #include "sensors/acceleration.h"

    void applyItermRelax(const int axis, const float iterm,
        const float gyroRate, float *itermErrorRate, float *currentPidSetpoint);
    void rotateItermAndAxisError(void);
    float pidLevel(int axis, const pidProfile_t *pidProfile,
        const rollAndPitchTrims_t *angleTrim, float rawSetpoint, float horizonLevelStrength);
    float calcHorizonLevelStrength(void);

    acc_t acc;
    gyro_t gyro;
    attitudeEulerAngles_t attitude;

    PG_REGISTER(rxConfig_t, rxConfig, PG_RX_CONFIG, 0);
    PG_REGISTER(accelerometerConfig_t, accelerometerConfig, PG_ACCELEROMETER_CONFIG, 0);
    PG_REGISTER(systemConfig_t, systemConfig, PG_SYSTEM_CONFIG, 2);
    PG_REGISTER(positionConfig_t, positionConfig, PG_SYSTEM_CONFIG, 4);
    PG_REGISTER(autopilotConfig_t, autopilotConfig, PG_AUTOPILOT, 0);

    float autopilotAngle[RP_AXIS_COUNT];

    PG_REGISTER(motorConfig_t, motorConfig, PG_MOTOR_CONFIG, 0);
    pidProfile_t *currentPidProfile;

    bool unitLaunchControlActive = false;
    launchControlMode_e unitLaunchControlMode = LAUNCH_CONTROL_MODE_NORMAL;
    bool unitCrashFlipModeActive = false;

    float getMotorMixRange(void) { return simulatedMotorMixRange; }
    float getSetpointRate(int axis) { return simulatedSetpointRate[axis]; }
    bool wasThrottleRaised(void) { return simulatedThrottleRaised; }
    float getRcDeflectionAbs(int axis) { return fabsf(simulatedRcDeflection[axis]); }

    // used by auto-disarm code
    float getMaxRcDeflectionAbs() { return fabsf(simulatedMaxRcDeflectionAbs); }
    float mixerGetRcThrottle() { return fabsf(simulatedMixerGetRcThrottle); }
    float mixerGetThrottle(void) { return simulatedThrottle; }
    float mixerGetAdrcThrottle(void) { return simulatedThrottle; }
    float mixerGetAdrcCommandedThrottle(void) { return simulatedCommandedThrottle; }


    bool isBelowLandingAltitude(void) { return simulatedBelowLandingAltitude; }
    bool isFixedWing(void) { return simulatedFixedWing; }
    float getMotorOutputRms(void) { return simulatedMotorOutputRms; }
    uint16_t getBatteryVoltageLatest(void) { return 0; }
    bool isYawFromAutopilot(void) { return false; }
    bool autopilotIsLanding(void) { return simulatedAutopilotLanding; }

    void systemBeep(bool) { }
    bool gyroOverflowDetected(void) { return false; }
    bool gyroYawSpinDetected(void) { return simulatedYawSpinDetected; }
    float getRcDeflection(int axis) { return simulatedRcDeflection[axis]; }
    float getRcDeflectionRaw(int axis) { return simulatedRcDeflection[axis]; }
    float getRawSetpoint(int axis) { return simulatedRawSetpoint[axis]; }
    float getFeedforward(int axis) {
        return simulatedSetpointRate[axis] - simulatedPrevSetpointRate[axis];
    }
    void beeperConfirmationBeeps(uint8_t) { }
    bool isLaunchControlActive(void) {return unitLaunchControlActive; }
    void disarm(flightLogDisarmReason_e) { disarmCount++; }
    bool isCrashFlipModeActive(void) { return unitCrashFlipModeActive; }
    float getMaxRcRate(int axis)
    {
        UNUSED(axis);
        float maxRate = simulatedMaxRate[axis];
        return maxRate;
    }
    void initRcProcessing(void) { }
}

pidProfile_t *pidProfile;

TEST(PidProfileStorageTest, RejectsProfilesFromBeforeSpeedCurveFields)
{
    const pgRegistry_t *registry = pgFind(PG_PID_PROFILE);
    ASSERT_NE(nullptr, registry);

    // Version 12 stored smaller array elements, so copying that array would
    // shift every profile after the first one into unrelated settings.
    uint8_t savedProfiles[PID_PROFILE_COUNT * 228];
    memset(savedProfiles, 0xFF, sizeof(savedProfiles));
    pgReset(registry);
    pidProfile_t defaults[PID_PROFILE_COUNT];
    memcpy(defaults, pidProfilesMutable(0), sizeof(defaults));

    EXPECT_FALSE(pgLoad(registry, savedProfiles, sizeof(savedProfiles), 12));
    EXPECT_EQ(0, memcmp(defaults, pidProfilesMutable(0), sizeof(defaults)));
}

TEST(PidProfileStorageTest, LoadsCurrentProfilesWithoutShiftingSettings)
{
    const pgRegistry_t *registry = pgFind(PG_PID_PROFILE);
    ASSERT_NE(nullptr, registry);
    pgReset(registry);
    for (unsigned i = 0; i < PID_PROFILE_COUNT; i++) {
        pidProfilesMutable(i)->pid[PID_ROLL].P = 77 + i;
        pidProfilesMutable(i)->speed_curve_vref = 30 + i;
    }
    pidProfile_t savedProfiles[PID_PROFILE_COUNT];
    ASSERT_EQ(sizeof(savedProfiles), pgStore(registry, savedProfiles, sizeof(savedProfiles)));
    ASSERT_TRUE(pgLoad(registry, savedProfiles, sizeof(savedProfiles), pgVersion(registry)));
    EXPECT_EQ(0, memcmp(savedProfiles, pidProfilesMutable(0), sizeof(savedProfiles)));
}

int loopIter = 0;

// Always use same defaults for testing in future releases even when defaults change
void setDefaultTestSettings(void)
{
    pgResetAll();
    pidProfile = pidProfilesMutable(1);
    currentPidProfile = pidProfile;
    pidProfile->pid[PID_ROLL]  =  { 40, 40, 30, 65, 0 };
    pidProfile->pid[PID_PITCH] =  { 58, 50, 35, 60, 0 };
    pidProfile->pid[PID_YAW]   =  { 70, 45, 20, 60, 0 };
    pidProfile->pid[PID_LEVEL] =  { 50, 50, 75, 50, 0 };

    // Compensate for the upscaling done on the yaw axis
    pidProfile->pid[PID_YAW].I = pidProfile->pid[PID_YAW].I / 2.5f;

    pidProfile->pidSumLimit = PIDSUM_LIMIT;        // 500
    pidProfile->pidSumLimitYaw = PIDSUM_LIMIT_YAW; // 400
    pidProfile->yaw_lowpass_hz = 0;
    pidProfile->dterm_lpf1_static_hz = 100;
    pidProfile->dterm_lpf2_static_hz = 0;
    pidProfile->dterm_notch_hz = 260;
    pidProfile->dterm_notch_cutoff = 160;
    pidProfile->dterm_lpf1_type = FILTER_SVF;
    pidProfile->itermWindup = 80;
    pidProfile->pidAtMinThrottle = PID_STABILISATION_ON;
    pidProfile->angle_limit = 60;
    pidProfile->feedforward_transition = 100;
    pidProfile->yawRateAccelLimit = 100;
    pidProfile->rateAccelLimit = 0;
    pidProfile->anti_gravity_gain = 10;
    pidProfile->crash_time = 500;
    pidProfile->crash_delay = 0;
    pidProfile->crash_recovery_angle = 10;
    pidProfile->crash_recovery_rate = 100;
    pidProfile->crash_dthreshold = 50;
    pidProfile->crash_gthreshold = 400;
    pidProfile->crash_setpoint_threshold = 350;
    pidProfile->crash_recovery = PID_CRASH_RECOVERY_OFF;
    pidProfile->horizon_limit_degrees = 135;
    pidProfile->horizon_ignore_sticks = false;
    pidProfile->crash_limit_yaw = 200;
    pidProfile->itermLimit = 150;
    pidProfile->throttle_boost = 0;
    pidProfile->throttle_boost_cutoff = 15;
    pidProfile->iterm_rotation = false;
    pidProfile->iterm_relax = ITERM_RELAX_OFF,
    pidProfile->iterm_relax_cutoff = 11,
    pidProfile->iterm_relax_type = ITERM_RELAX_SETPOINT,
    pidProfile->launchControlMode = LAUNCH_CONTROL_MODE_NORMAL,
    pidProfile->launchControlGain = 40,
    pidProfile->level_race_mode = false,

    gyro.targetLooptime = 8000;
}

timeUs_t currentTestTime(void)
{
    return targetPidLooptime * loopIter++;
}

void resetTest(void)
{
    loopIter = 0;
    pidRuntime.tpaFactor = 1.0f;
    pidRuntime.inCrashRecoveryMode = false;
#ifdef USE_WING
    for (int axis = FD_ROLL; axis <= FD_YAW; ++axis) {
        pidRuntime.tpaFactorSterm[axis] = 1.0f;
    }
#endif
    simulatedMotorMixRange = 0.0f;
    simulatedYawSpinDetected = false;
    simulatedThrottle = 0.0f;
    simulatedCommandedThrottle = 0.0f;

    pidStabilisationState(PID_STABILISATION_OFF);
    DISABLE_ARMING_FLAG(ARMED);

    setDefaultTestSettings();
    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        pidData[axis].P = 0;
        pidData[axis].I = 0;
        pidData[axis].D = 0;
        pidData[axis].F = 0;
        pidData[axis].S = 0;
        pidData[axis].Sum = 0;
        simulatedSetpointRate[axis] = 0;
        simulatedPrevSetpointRate[axis] = 0;
        simulatedRcDeflection[axis] = 0;
        simulatedRawSetpoint[axis] = 0;
        gyro.gyroADCf[axis] = 0;
    }
    attitude.values.roll = 0;
    attitude.values.pitch = 0;
    attitude.values.yaw = 0;

    flightModeFlags = 0;
    simulatedBelowLandingAltitude = false;
    simulatedFixedWing = false;
    simulatedAutopilotLanding = false;
    simulatedMotorOutputRms = 0.0f;
    acc.jerkMagnitude = 0.0f;
    unitLaunchControlActive = false;
    unitCrashFlipModeActive = false;
    pidProfile->launchControlMode = unitLaunchControlMode;
    pidInit(pidProfile);
#ifdef USE_ADRC
    adrcResetAll(&pidRuntime.adrc);
    pidRuntime.adrc.wasArmed = false;
#endif
    loadControlRateProfile();

    // Run pidloop for a while after reset
    for (int loop = 0; loop < 20; loop++) {
        pidController(pidProfile, currentTestTime());
    }
}

void setStickPosition(int axis, float stickRatio)
{
    simulatedPrevSetpointRate[axis] = simulatedSetpointRate[axis];
    simulatedSetpointRate[axis] = 1998.0f * stickRatio;
    simulatedRcDeflection[axis] = stickRatio;
}

// All calculations will have 10% tolerance
float calculateTolerance(float input)
{
    return fabsf(input * 0.1f);
}

TEST(pidControllerTest, testInitialisation)
{
    resetTest();

    // In initial state PIDsums should be 0
    for (int axis = 0; axis <= FD_YAW; axis++) {
        EXPECT_FLOAT_EQ(0, pidData[axis].P);
        EXPECT_FLOAT_EQ(0, pidData[axis].I);
        EXPECT_FLOAT_EQ(0, pidData[axis].D);
    }
}

TEST(pidControllerTest, testStabilisationDisabled)
{
    ENABLE_ARMING_FLAG(ARMED);
    // Run few loops to make sure there is no error building up when stabilisation disabled

    for (int loop = 0; loop < 10; loop++) {
        pidController(pidProfile, currentTestTime());

        // PID controller should not do anything, while stabilisation disabled
        EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].P);
        EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].P);
        EXPECT_FLOAT_EQ(0, pidData[FD_YAW].P);
        EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].I);
        EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].I);
        EXPECT_FLOAT_EQ(0, pidData[FD_YAW].I);
        EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].D);
        EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].D);
        EXPECT_FLOAT_EQ(0, pidData[FD_YAW].D);
    }
}

TEST(pidControllerTest, testPidLoop)
{
    // Make sure to start with fresh values
    resetTest();
    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);

    pidController(pidProfile, currentTestTime());

    // Loop 1 - Expecting zero since there is no error
    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].P);
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].P);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].P);
    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].I);
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].I);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].I);
    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].D);
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].D);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].D);

    // Add some rotation on ROLL to generate error
    gyro.gyroADCf[FD_ROLL] = 100;
    pidController(pidProfile, currentTestTime());

    // Loop 2 - Expect PID loop reaction to ROLL error
    EXPECT_NEAR(-128.1, pidData[FD_ROLL].P, calculateTolerance(-128.1));
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].P);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].P);
    EXPECT_NEAR(-7.8, pidData[FD_ROLL].I, calculateTolerance(-7.8));
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].I);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].I);
    EXPECT_NEAR(-198.4, pidData[FD_ROLL].D, calculateTolerance(-198.4));
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].D);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].D);

    // Add some rotation on PITCH to generate error
    gyro.gyroADCf[FD_PITCH] = -100;
    pidController(pidProfile, currentTestTime());

    // Loop 3 - Expect PID loop reaction to PITCH error, ROLL is still in error
    EXPECT_NEAR(-128.1, pidData[FD_ROLL].P, calculateTolerance(-128.1));
    EXPECT_NEAR(185.8, pidData[FD_PITCH].P, calculateTolerance(185.8));
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].P);
    EXPECT_NEAR(-15.6, pidData[FD_ROLL].I, calculateTolerance(-15.6));
    EXPECT_NEAR(9.8, pidData[FD_PITCH].I, calculateTolerance(9.8));
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].I);
    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].D);
    EXPECT_NEAR(231.4, pidData[FD_PITCH].D, calculateTolerance(231.4));
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].D);

    // Add some rotation on YAW to generate error, but not enough to trigger pidSumLimitYaw
    gyro.gyroADCf[FD_YAW] = 10;
    pidController(pidProfile, currentTestTime());

    // Loop 4 - Expect PID loop reaction to PITCH error, ROLL and PITCH are still in error
    EXPECT_NEAR(-128.1, pidData[FD_ROLL].P, calculateTolerance(-128.1));
    EXPECT_NEAR(185.8, pidData[FD_PITCH].P, calculateTolerance(185.8));
    EXPECT_NEAR(-22.4, pidData[FD_YAW].P, calculateTolerance(-22.4));
    EXPECT_NEAR(-23.5, pidData[FD_ROLL].I, calculateTolerance(-23.5));
    EXPECT_NEAR(19.6, pidData[FD_PITCH].I, calculateTolerance(19.6));
    EXPECT_NEAR(-0.87, pidData[FD_YAW].I, calculateTolerance(-0.87));
    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].D);
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].D);

    // Simulate Iterm growth if not saturated
    pidController(pidProfile, currentTestTime());
    EXPECT_NEAR(-31.3, pidData[FD_ROLL].I, calculateTolerance(-31.3));
    EXPECT_NEAR(29.3, pidData[FD_PITCH].I, calculateTolerance(29.3));
    EXPECT_NEAR(-1.76, pidData[FD_YAW].I, calculateTolerance(-1.76));
        EXPECT_NEAR(-24.2, pidData[FD_YAW].Sum, calculateTolerance(-24.2));

    // Match the stick to gyro to stop error
    simulatedSetpointRate[FD_ROLL] = 100;
    simulatedSetpointRate[FD_PITCH] = -100;
    simulatedSetpointRate[FD_YAW] = 10; // error

    pidController(pidProfile, currentTestTime());
    // Iterm is stalled as it is not accumulating anymore
    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].P);
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].P);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].P);
    EXPECT_NEAR(-31.3, pidData[FD_ROLL].I, calculateTolerance(-31.3));
    EXPECT_NEAR(29.3, pidData[FD_PITCH].I, calculateTolerance(29.3));
    EXPECT_NEAR(-1.76, pidData[FD_YAW].I, calculateTolerance(-1.76));
    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].D);
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].D);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].D);


    for(int loop = 0; loop < 5; loop++) {
        pidController(pidProfile, currentTestTime());
    }
    // Iterm is stalled as it is not accumulating anymore
    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].P);
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].P);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].P);
    EXPECT_NEAR(-31.3, pidData[FD_ROLL].I, calculateTolerance(-31.3));
    EXPECT_NEAR(29.3, pidData[FD_PITCH].I, calculateTolerance(29.3));
    EXPECT_NEAR(-1.76, pidData[FD_YAW].I, calculateTolerance(-1.76));
    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].D);
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].D);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].D);

    // Now disable Stabilisation
    pidStabilisationState(PID_STABILISATION_OFF);
    pidController(pidProfile, currentTestTime());

    // Should all be zero again
    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].P);
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].P);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].P);
    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].I);
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].I);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].I);
    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].D);
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].D);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].D);
}

TEST(pidControllerTest, testPidLevel)
{
    // Make sure to start with fresh values
    resetTest();
    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);

    // Test Angle mode response
    enableFlightMode(ANGLE_MODE);
    float currentPidSetpointRoll = 0;
    float currentPidSetpointPitch = 0;
    float calculatedAngleSetpoint = 0;
    rollAndPitchTrims_t angleTrim = { { 0, 0 } };

    calculatedAngleSetpoint = pidLevel(FD_ROLL, pidProfile, &angleTrim, currentPidSetpointRoll, calcHorizonLevelStrength());
    EXPECT_FLOAT_EQ(0, calculatedAngleSetpoint);
    calculatedAngleSetpoint = pidLevel(FD_PITCH, pidProfile, &angleTrim, currentPidSetpointPitch, calcHorizonLevelStrength());
    EXPECT_FLOAT_EQ(0, calculatedAngleSetpoint);

    currentPidSetpointRoll = 200;
    calculatedAngleSetpoint = pidLevel(FD_ROLL, pidProfile, &angleTrim, currentPidSetpointRoll, calcHorizonLevelStrength());
    EXPECT_FLOAT_EQ(51.456356, calculatedAngleSetpoint);
    currentPidSetpointPitch = -200;
    calculatedAngleSetpoint = pidLevel(FD_PITCH, pidProfile, &angleTrim, currentPidSetpointPitch, calcHorizonLevelStrength());
    EXPECT_FLOAT_EQ(-51.456356, calculatedAngleSetpoint);

    currentPidSetpointRoll = 400;
    calculatedAngleSetpoint = pidLevel(FD_ROLL, pidProfile, &angleTrim, currentPidSetpointRoll, calcHorizonLevelStrength());
    EXPECT_FLOAT_EQ(128.94597, calculatedAngleSetpoint);
    currentPidSetpointPitch = -400;
    calculatedAngleSetpoint = pidLevel(FD_PITCH, pidProfile, &angleTrim, currentPidSetpointPitch, calcHorizonLevelStrength());
    EXPECT_FLOAT_EQ(-128.94597, calculatedAngleSetpoint);

    // Test attitude response
    attitude.values.roll = -275;
    attitude.values.pitch = 275;
    calculatedAngleSetpoint = pidLevel(FD_ROLL, pidProfile, &angleTrim, currentPidSetpointRoll, calcHorizonLevelStrength());
    EXPECT_FLOAT_EQ(242.76686, calculatedAngleSetpoint);
    calculatedAngleSetpoint = pidLevel(FD_PITCH, pidProfile, &angleTrim, currentPidSetpointPitch, calcHorizonLevelStrength());
    EXPECT_FLOAT_EQ(-242.76686, calculatedAngleSetpoint);

    // Disable ANGLE_MODE
    disableFlightMode(ANGLE_MODE);
    calculatedAngleSetpoint = pidLevel(FD_ROLL, pidProfile, &angleTrim, currentPidSetpointRoll, calcHorizonLevelStrength());
    EXPECT_FLOAT_EQ(393.44571, calculatedAngleSetpoint);
    calculatedAngleSetpoint = pidLevel(FD_PITCH, pidProfile, &angleTrim, currentPidSetpointPitch, calcHorizonLevelStrength());
    EXPECT_FLOAT_EQ(-392.88422, calculatedAngleSetpoint);

    // Test level mode expo
    enableFlightMode(ANGLE_MODE);
    attitude.values.roll = 0;
    attitude.values.pitch = 0;
    currentPidSetpointRoll = 400;
    currentPidSetpointPitch = -400;
    // need to set some rates type and some expo here ??? HELP !!
    calculatedAngleSetpoint = pidLevel(FD_ROLL, pidProfile, &angleTrim, currentPidSetpointRoll, calcHorizonLevelStrength());
    EXPECT_FLOAT_EQ(231.55479, calculatedAngleSetpoint);
    calculatedAngleSetpoint = pidLevel(FD_PITCH, pidProfile, &angleTrim, currentPidSetpointPitch, calcHorizonLevelStrength());
    EXPECT_FLOAT_EQ(-231.55479, calculatedAngleSetpoint);
}


TEST(pidControllerTest, testPidHorizon)
{
    resetTest();
    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);
    enableFlightMode(HORIZON_MODE);

    // Test stick response greater than default limit of 0.75
    setStickPosition(FD_ROLL, 0.76f);
    setStickPosition(FD_PITCH, -0.76f);
    EXPECT_FLOAT_EQ(0.0f, calcHorizonLevelStrength());

    // Return sticks to center, should expect some levelling, but will be delayed
    setStickPosition(FD_ROLL, 0);
    setStickPosition(FD_PITCH, 0);
    EXPECT_FLOAT_EQ(0.0078740157, calcHorizonLevelStrength());

    // Test small stick response when flat, considering delay
    setStickPosition(FD_ROLL, 0.1f);
    setStickPosition(FD_PITCH, -0.1f);
    EXPECT_NEAR(0.01457f, calcHorizonLevelStrength(), calculateTolerance(0.01457));

    // Test larger stick response when flat
    setStickPosition(FD_ROLL, 0.5f);
    setStickPosition(FD_PITCH, -0.5f);
    EXPECT_NEAR(0.0166, calcHorizonLevelStrength(), calculateTolerance(0.0166));

    // set attitude of craft to 90 degrees
    attitude.values.roll = 900;
    attitude.values.pitch = 900;

    // Test centered sticks at 90 degrees
    setStickPosition(FD_ROLL, 0);
    setStickPosition(FD_PITCH, 0);
    // with gain of 50, and max angle of 135 deg, strength = 0.5 * (135-90) / 90 ie 0.5 * 45/136 or 0.5 * 0.333 = 0.166
    EXPECT_NEAR(0.0193f, calcHorizonLevelStrength(), calculateTolerance(0.0193));

    // Test small stick response at 90 degrees
    setStickPosition(FD_ROLL, 0.1f);
    setStickPosition(FD_PITCH, -0.1f);
    EXPECT_NEAR(0.0213f, calcHorizonLevelStrength(), calculateTolerance(0.0213));

    // Test larger stick response at 90 degrees
    setStickPosition(FD_ROLL, 0.5f);
    setStickPosition(FD_PITCH, -0.5f);
    EXPECT_NEAR(0.0218f, calcHorizonLevelStrength(), calculateTolerance(0.0218));

    // set attitude of craft to 120 degrees, inside limit of 135
    attitude.values.roll = 1200;
    attitude.values.pitch = 1200;

    // Test centered sticks at 120 degrees
    setStickPosition(FD_ROLL, 0);
    setStickPosition(FD_PITCH, 0);
    EXPECT_NEAR(0.0224f, calcHorizonLevelStrength(), calculateTolerance(0.0224));

    // Test small stick response at 120 degrees
    setStickPosition(FD_ROLL, 0.1f);
    setStickPosition(FD_PITCH, -0.1f);
    EXPECT_NEAR(0.0228f, calcHorizonLevelStrength(), calculateTolerance(0.0228));

    // Test larger stick response at 120 degrees
    setStickPosition(FD_ROLL, 0.5f);
    setStickPosition(FD_PITCH, -0.5f);
    EXPECT_NEAR(0.018f, calcHorizonLevelStrength(), calculateTolerance(0.018));

    // set attitude of craft to 1500 degrees, outside limit of 135
    attitude.values.roll = 1500;
    attitude.values.pitch = 1500;

    // Test centered sticks at 150 degrees - should be zero at any stick angle
    setStickPosition(FD_ROLL, 0);
    setStickPosition(FD_PITCH, 0);
    EXPECT_NEAR(0.0f, calcHorizonLevelStrength(), calculateTolerance(0.0));

    setStickPosition(FD_ROLL, 0.5f);
    setStickPosition(FD_PITCH, -0.5f);
    EXPECT_NEAR(0.0f, calcHorizonLevelStrength(), calculateTolerance(0.0));

}

// trying to fix



TEST(pidControllerTest, testMixerSaturation)
{
    resetTest();

    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);

    pidRuntime.itermLimit = 400;
    pidRuntime.itermLimitYaw = 320;

    // Test full stick response
    setStickPosition(FD_ROLL, 1.0f);
    setStickPosition(FD_PITCH, -1.0f);
    setStickPosition(FD_YAW, 1.0f);
    pidController(pidProfile, currentTestTime());

    // Expect iterm accumulation for all axes because at this point, pidSum is not at limit
    EXPECT_NEAR(156.2f, pidData[FD_ROLL].I, calculateTolerance(156.2f));
    EXPECT_NEAR(-195.3f, pidData[FD_PITCH].I, calculateTolerance(-195.3f));
    EXPECT_NEAR(7.0f, pidData[FD_YAW].I, calculateTolerance(7.0f));

     // ????? why such slow yaw iTerm growth ?? this is not what I see in the real logs == strange

    // Check for iterm growth, should not reach limits yet
    pidController(pidProfile, currentTestTime());
    EXPECT_NEAR(312.4f, pidData[FD_ROLL].I, calculateTolerance(312.4f));
    EXPECT_NEAR(-390.6f, pidData[FD_PITCH].I, calculateTolerance(-390.6));
    EXPECT_NEAR(21.1f, pidData[FD_YAW].I, calculateTolerance(21.1));

    // Expect iterm  roll + pitch to stop at limit of 400
    // yaw is still growing,
    pidController(pidProfile, currentTestTime());
    EXPECT_NEAR(400.0f, pidData[FD_ROLL].I, calculateTolerance(400.0f));
    EXPECT_NEAR(-400.0f, pidData[FD_PITCH].I, calculateTolerance(-400.0f));
    EXPECT_NEAR(42.2f, pidData[FD_YAW].I, calculateTolerance(42.2f));

    // run some more loops, check all iTerm values are at their limit
    for (int loop = 0; loop < 7; loop++) {
        pidController(pidProfile, currentTestTime());
    }
    EXPECT_NEAR(400, pidData[FD_ROLL].I, calculateTolerance(400));
    EXPECT_NEAR(-400, pidData[FD_PITCH].I, calculateTolerance(-400));
    EXPECT_NEAR(320, pidData[FD_YAW].I, calculateTolerance(320));

    // Test that the added i term gain from Anti Gravity
    // is also limited
    resetTest();
    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);
    pidRuntime.itermLimit = 400;
    pidRuntime.itermLimitYaw = 320;

    setStickPosition(FD_ROLL, 1.0f);
    setStickPosition(FD_PITCH, -1.0f);
    setStickPosition(FD_YAW, 1.0f);
    const bool prevAgState = pidRuntime.antiGravityEnabled;
    const float prevAgTrhottleD = pidRuntime.antiGravityThrottleD;
    pidRuntime.antiGravityEnabled = true;
    pidRuntime.antiGravityThrottleD = 1.0;

    pidController(pidProfile, currentTestTime());

    // Expect more iterm accumulation than before on pitch and roll, no change on yaw
    // without antigravity values were 156, 195, 7
    EXPECT_NEAR(210.6, pidData[FD_ROLL].I, calculateTolerance(210.6f));
    EXPECT_NEAR(-249.6f, pidData[FD_PITCH].I, calculateTolerance(-249.6f));
    EXPECT_NEAR(7.0f, pidData[FD_YAW].I, calculateTolerance(7.0f));

    // run again and should expect to hit the limit on pitch and roll but yaw unaffected
    pidController(pidProfile, currentTestTime());
    EXPECT_NEAR(400, pidData[FD_ROLL].I, calculateTolerance(400));
    EXPECT_NEAR(-400, pidData[FD_PITCH].I, calculateTolerance(-400));
    EXPECT_NEAR(21.0f, pidData[FD_YAW].I, calculateTolerance(21.0f));

    pidRuntime.antiGravityEnabled = prevAgState;
    pidRuntime.antiGravityThrottleD = prevAgTrhottleD;

    // Test that i term is limited on yaw at 320  when only yaw is saturated
    resetTest();
    ENABLE_ARMING_FLAG(ARMED);
    pidRuntime.itermLimit = 400;
    pidRuntime.itermLimitYaw = 320;

    pidStabilisationState(PID_STABILISATION_ON);
    setStickPosition(FD_ROLL, 0.0f);
    setStickPosition(FD_PITCH, 0.0f);
    setStickPosition(FD_YAW, 0.5f);

    for (int loop = 0; loop < 7; loop++) {
        pidController(pidProfile, currentTestTime());
    }

    EXPECT_NEAR(0, pidData[FD_ROLL].I, calculateTolerance(0));
    EXPECT_NEAR(0, pidData[FD_PITCH].I, calculateTolerance(0));
    EXPECT_NEAR(197, pidData[FD_YAW].I, calculateTolerance(197));

    pidController(pidProfile, currentTestTime());
    EXPECT_NEAR(253, pidData[FD_YAW].I, calculateTolerance(320));

    pidController(pidProfile, currentTestTime());
    EXPECT_NEAR(320, pidData[FD_YAW].I, calculateTolerance(320));

    pidController(pidProfile, currentTestTime());
    EXPECT_NEAR(0, pidData[FD_ROLL].I, calculateTolerance(0));
    EXPECT_NEAR(0, pidData[FD_PITCH].I, calculateTolerance(0));
    EXPECT_NEAR(320, pidData[FD_YAW].I, calculateTolerance(320));
}

// #15910: During crash flip, the anti-gravity throttle filter does not get an input.
// Thus, pidController() must not multiply antiGravityThrottleD by the gain on each loop.
TEST(pidControllerTest, testAntiGravityNotCompoundedWhenFilterNotFed)
{
    resetTest();
    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);

    const bool prevAgState = pidRuntime.antiGravityEnabled;
    const uint8_t prevDebugMode = debugMode;
    pidRuntime.antiGravityEnabled = true;
    debugMode = DEBUG_ANTI_GRAVITY;
    // A small filter output that remains after an earlier throttle movement
    const float residualThrottleD = 0.1f;
    pidRuntime.antiGravityThrottleD = residualThrottleD;

    // A gyro error gives a P term that is not zero. Thus, the test uses the P boost.
    gyro.gyroADCf[FD_ROLL] = 100;
    gyro.gyroADCf[FD_PITCH] = -100;

    pidController(pidProfile, currentTestTime());
    // The yaw loop sets itermAccelerator to zero. Thus, use the debug values of the I and P gain multipliers.
    const int16_t expectedIGainMultiplier = debug[2];
    const int16_t expectedPGainMultiplier = debug[3];
    EXPECT_GT(expectedIGainMultiplier, 1000);
    EXPECT_GT(expectedPGainMultiplier, 1000);

    // If the filter does not write a new value, a scale in place with a gain of 10 gives inf in approximately 40 loops
    for (int loop = 0; loop < 100; loop++) {
        pidController(pidProfile, currentTestTime());
    }

    EXPECT_FLOAT_EQ(residualThrottleD, pidRuntime.antiGravityThrottleD);
    EXPECT_EQ(expectedIGainMultiplier, debug[2]);
    EXPECT_EQ(expectedPGainMultiplier, debug[3]);
    for (int axis = FD_ROLL; axis <= FD_PITCH; axis++) {
        EXPECT_TRUE(std::isfinite(pidData[axis].P));
        EXPECT_TRUE(std::isfinite(pidData[axis].I));
        EXPECT_TRUE(std::isfinite(pidData[axis].Sum));
    }

    pidRuntime.antiGravityEnabled = prevAgState;
    debugMode = prevDebugMode;
}

#ifdef USE_ADRC
#ifdef USE_THRUST_LINEARIZATION
TEST(pidControllerTest, testProductionThrustLinearization)
{
    resetTest();
    pidProfile->thrustLinearization = 20;
    pidInitConfig(pidProfile);
    // Fixed reference values, also checked at the ADRC mixer's physical-domain output.
    EXPECT_NEAR(0.352f, pidCompensateThrustLinearization(0.4f), 1e-6f);
    EXPECT_NEAR(0.40031985664f, pidApplyThrustLinearization(0.352f), 1e-6f);
    EXPECT_FLOAT_EQ(0.0f, pidApplyThrustLinearization(0.0f));
    EXPECT_FLOAT_EQ(1.0f, pidApplyThrustLinearization(1.0f));
    pidProfile->thrustLinearization = 0;
    pidInitConfig(pidProfile);
    EXPECT_FLOAT_EQ(0.4f, pidCompensateThrustLinearization(0.4f));
    EXPECT_FLOAT_EQ(0.4f, pidApplyThrustLinearization(0.4f));
}
#endif

TEST(pidControllerTest, testAdrcZeroThrottlePreservesPublishedDisturbance)
{
    float referenceSum[8][XYZ_AXIS_COUNT];
    float referenceZ3[8][XYZ_AXIS_COUNT];
    for (int reset = 0; reset <= 1; ++reset) {
        resetTest();
        pidProfile->pid_type = PID_TYPE_ADRC;
        pidProfile->adrc.gyroFilterHz = 0;
        pidInit(pidProfile);
        ENABLE_ARMING_FLAG(ARMED);
        pidStabilisationState(PID_STABILISATION_ON);
        simulatedThrottle = 0.0f;
        simulatedCommandedThrottle = 0.0f;
        pidRuntime.adrc.wasArmed = true;
        pidRuntime.adrc.liftoff = true;
        for (int axis = FD_ROLL; axis <= FD_YAW; ++axis) {
            pidRuntime.adrc.z3[axis] = 10.0f * pidRuntime.adrc.coefficient[axis].b0;
        }
        pidSetItermReset(reset);
        for (int loop = 0; loop < 8; ++loop) {
            pidController(pidProfile, currentTestTime());
            for (int axis = FD_ROLL; axis <= FD_YAW; ++axis) {
                EXPECT_GT(fabsf(pidData[axis].I), 1.0f);
                EXPECT_NEAR(pidData[axis].Sum, pidData[axis].P + pidData[axis].I
                    + pidData[axis].D + pidData[axis].F + pidData[axis].S, 0.0001f);
                if (!reset) {
                    referenceSum[loop][axis] = pidData[axis].Sum;
                    referenceZ3[loop][axis] = pidRuntime.adrc.z3[axis];
                } else {
                    EXPECT_FLOAT_EQ(referenceSum[loop][axis], pidData[axis].Sum);
                    EXPECT_FLOAT_EQ(referenceZ3[loop][axis], pidRuntime.adrc.z3[axis]);
                }
            }
        }
    }
    pidSetItermReset(false);
}

TEST(pidControllerTest, testAdrcPOutputIsUnaffectedByAntiGravity)
{
    float referenceP[XYZ_AXIS_COUNT];
    for (int enabled = 0; enabled <= 1; ++enabled) {
        resetTest();
        pidProfile->pid_type = PID_TYPE_ADRC;
        pidProfile->adrc_ground_wc = 0;
        pidInit(pidProfile);
        ENABLE_ARMING_FLAG(ARMED);
        pidStabilisationState(PID_STABILISATION_ON);
        simulatedThrottle = 0.5f;
        simulatedCommandedThrottle = 0.5f;
        simulatedSetpointRate[FD_ROLL] = 100.0f;
        simulatedSetpointRate[FD_PITCH] = -100.0f;
        pidRuntime.antiGravityEnabled = enabled;
        pidRuntime.antiGravityThrottleD = 0.1f;

        pidController(pidProfile, currentTestTime());

        for (int axis = FD_ROLL; axis <= FD_PITCH; ++axis) {
            ASSERT_GT(fabsf(pidData[axis].P), 1.0f);
            if (!enabled) {
                referenceP[axis] = pidData[axis].P;
            } else {
                // Upstream's scaled derivative must still be bypassed for ADRC P.
                EXPECT_FLOAT_EQ(referenceP[axis], pidData[axis].P);
            }
        }
        if (enabled) {
            EXPECT_FLOAT_EQ(0.1f, pidRuntime.antiGravityThrottleD);
        }
    }
    pidRuntime.antiGravityEnabled = false;
}
#endif

TEST(pidControllerTest, testiTermWindup)
{
    resetTest();
    ENABLE_ARMING_FLAG(ARMED);
    // simulate the outcome with iterm_windup of 50
    pidRuntime.itermLimit = 200;
    pidRuntime.itermLimitYaw = 160;

    pidStabilisationState(PID_STABILISATION_ON);
    setStickPosition(FD_ROLL, 0.12f);
    setStickPosition(FD_PITCH, 0.12f);
    setStickPosition(FD_YAW, 0.12f);

    for (int loop = 0; loop < 7; loop++) {
        pidController(pidProfile, currentTestTime());
    }

    EXPECT_NEAR(131, pidData[FD_ROLL].I, calculateTolerance(131));
    EXPECT_NEAR(164, pidData[FD_PITCH].I, calculateTolerance(164));
    EXPECT_NEAR(126, pidData[FD_YAW].I, calculateTolerance(126));

    pidController(pidProfile, currentTestTime());
    EXPECT_NEAR(150, pidData[FD_ROLL].I, calculateTolerance(150));
    EXPECT_NEAR(200, pidData[FD_PITCH].I, calculateTolerance(200));
    EXPECT_NEAR(137, pidData[FD_YAW].I, calculateTolerance(137));

    pidController(pidProfile, currentTestTime());
    EXPECT_NEAR(169, pidData[FD_ROLL].I, calculateTolerance(200));
    EXPECT_NEAR(200, pidData[FD_PITCH].I, calculateTolerance(200));
    EXPECT_NEAR(160, pidData[FD_YAW].I, calculateTolerance(160));

    pidController(pidProfile, currentTestTime());
    EXPECT_NEAR(200, pidData[FD_ROLL].I, calculateTolerance(200));
    EXPECT_NEAR(200, pidData[FD_PITCH].I, calculateTolerance(200));
    EXPECT_NEAR(160, pidData[FD_YAW].I, calculateTolerance(320));
}

// TODO - Add more scenarios
TEST(pidControllerTest, testCrashRecoveryMode)
{
    resetTest();
    pidProfile->crash_recovery = PID_CRASH_RECOVERY_ON;
    pidInit(pidProfile);
    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);
    sensorsSet(SENSOR_ACC);

    EXPECT_FALSE(crashRecoveryModeActive());

    int loopsToCrashTime = (int)((pidProfile->crash_time * 1000) / targetPidLooptime) + 1;

    // generate crash detection for roll axis
    gyro.gyroADCf[FD_ROLL]  = 800;
    simulatedMotorMixRange = 1.2f;
    for (int loop =0; loop <= loopsToCrashTime; loop++) {
        gyro.gyroADCf[FD_ROLL] += gyro.gyroADCf[FD_ROLL];
        // advance the time to avoid initialized state prevention of crash recovery
        pidController(pidProfile, currentTestTime() + 2000000);
    }

    EXPECT_TRUE(crashRecoveryModeActive());
    // Add additional verifications
}

#ifdef USE_ADRC
static void prepareCrashRecoveryTest(pidType_e pidType, pidCrashRecovery_e crashRecovery, bool gpsRescue)
{
    resetTest();
    pidProfile->pid_type = pidType;
    pidProfile->pid[PID_ROLL].D = 0;
    pidProfile->pid[PID_PITCH].D = 0;
    pidProfile->pid[PID_YAW].D = 0;
    pidProfile->crash_recovery = crashRecovery;
    pidInit(pidProfile);

    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);
    sensorsSet(SENSOR_ACC);
    if (gpsRescue) {
        ENABLE_FLIGHT_MODE(GPS_RESCUE_MODE);
    }
    simulatedMotorMixRange = 1.2f;

    // Prime the static D-term history and, for GPS Rescue, start its one-second
    // crash-detection guard before applying the gyro step.
    gyro.gyroADCf[FD_ROLL] = 0.0f;
    pidController(pidProfile, 2000000);
}

static void triggerRollCrash(void)
{
    gyro.gyroADCf[FD_ROLL] = 800.0f;
    pidController(pidProfile, 4000000);
}

TEST(pidControllerTest, testAdrcCrashDetectionAndItermSuppressionDoNotRequireClassicD)
{
    prepareCrashRecoveryTest(PID_TYPE_ADRC, PID_CRASH_RECOVERY_ON, false);
    pidRuntime.adrc.z3[FD_ROLL] = pidProfile->pidSumLimit * pidRuntime.adrc.coefficient[FD_ROLL].b0;

    triggerRollCrash();

    EXPECT_TRUE(crashRecoveryModeActive());
    EXPECT_FLOAT_EQ(0.0f, pidData[FD_ROLL].I);
    EXPECT_FLOAT_EQ(0.0f, pidRuntime.adrc.z3[FD_ROLL]);
}

TEST(pidControllerTest, testAdrcGpsRescueCrashDetectionAndItermSuppressionDoNotRequireClassicD)
{
    prepareCrashRecoveryTest(PID_TYPE_ADRC, PID_CRASH_RECOVERY_OFF, true);
    pidRuntime.adrc.z3[FD_ROLL] = pidProfile->pidSumLimit * pidRuntime.adrc.coefficient[FD_ROLL].b0;

    triggerRollCrash();

    EXPECT_TRUE(crashRecoveryModeActive());
    EXPECT_FLOAT_EQ(0.0f, pidData[FD_ROLL].I);
    EXPECT_FLOAT_EQ(0.0f, pidRuntime.adrc.z3[FD_ROLL]);
}

TEST(pidControllerTest, testAdrcPitchCrashClearsEarlierAxisItermInSameLoop)
{
    prepareCrashRecoveryTest(PID_TYPE_ADRC, PID_CRASH_RECOVERY_ON, false);
    pidRuntime.adrc.z3[FD_ROLL] = pidProfile->pidSumLimit * pidRuntime.adrc.coefficient[FD_ROLL].b0;

    gyro.gyroADCf[FD_PITCH] = 800.0f;
    pidController(pidProfile, 4000000);

    EXPECT_TRUE(crashRecoveryModeActive());
    EXPECT_FLOAT_EQ(0.0f, pidData[FD_ROLL].I);
    EXPECT_FLOAT_EQ(0.0f, pidRuntime.adrc.z3[FD_ROLL]);
    const float sumWithoutI = pidData[FD_ROLL].P + pidData[FD_ROLL].D
        + pidData[FD_ROLL].F + pidData[FD_ROLL].S;
    EXPECT_FLOAT_EQ(sumWithoutI, pidData[FD_ROLL].Sum);
    EXPECT_FLOAT_EQ(constrainf(sumWithoutI, -pidProfile->pidSumLimit, pidProfile->pidSumLimit),
        pidRuntime.adrc.lastOutput[FD_ROLL]);
}

TEST(pidControllerTest, testAdrcCrashRecoveryExitKeepsItermBumpless)
{
    prepareCrashRecoveryTest(PID_TYPE_ADRC, PID_CRASH_RECOVERY_ON, false);
    const timeUs_t crashTimeUs = 3000000;
    pidRuntime.inCrashRecoveryMode = true;
    pidRuntime.crashDetectedAtUs = crashTimeUs;
    for (int axis = FD_ROLL; axis <= FD_YAW; ++axis) {
        const float sumLimit = (axis == FD_YAW) ? pidProfile->pidSumLimitYaw : pidProfile->pidSumLimit;
        pidRuntime.adrc.z3[axis] = sumLimit * pidRuntime.adrc.coefficient[axis].b0;
    }

    pidController(pidProfile, crashTimeUs + targetPidLooptime);
    EXPECT_TRUE(crashRecoveryModeActive());
    for (int axis = FD_ROLL; axis <= FD_YAW; ++axis) {
        EXPECT_FLOAT_EQ(0.0f, pidData[axis].I);
        EXPECT_FLOAT_EQ(0.0f, pidData[axis].Sum);
        EXPECT_FLOAT_EQ(0.0f, pidRuntime.adrc.z3[axis]);
        EXPECT_FLOAT_EQ(0.0f, pidRuntime.adrc.lastOutput[axis]);
        const float sumLimit = (axis == FD_YAW) ? pidProfile->pidSumLimitYaw : pidProfile->pidSumLimit;
        pidRuntime.adrc.z3[axis] = sumLimit * pidRuntime.adrc.coefficient[axis].b0;
    }

    simulatedMotorMixRange = 0.0f;
    gyro.gyroADCf[FD_ROLL] = 0.0f;
    pidController(pidProfile, crashTimeUs + 2 * targetPidLooptime);
    EXPECT_FALSE(crashRecoveryModeActive());
    for (int axis = FD_ROLL; axis <= FD_YAW; ++axis) {
        EXPECT_FLOAT_EQ(0.0f, pidData[axis].I);
        EXPECT_FLOAT_EQ(0.0f, pidData[axis].Sum);
        EXPECT_FLOAT_EQ(0.0f, pidRuntime.adrc.z3[axis]);
        EXPECT_FLOAT_EQ(0.0f, pidRuntime.adrc.lastOutput[axis]);
    }

    pidController(pidProfile, crashTimeUs + 3 * targetPidLooptime);
    for (int axis = FD_ROLL; axis <= FD_YAW; ++axis) {
        EXPECT_FLOAT_EQ(0.0f, pidData[axis].I);
    }
}

TEST(pidControllerTest, testAdrcCrashRecoveryEnforcesCrashLimitYaw)
{
    prepareCrashRecoveryTest(PID_TYPE_ADRC, PID_CRASH_RECOVERY_ON, false);
    pidProfile->adrc.gyroFilterHz = 0;
    pidProfile->crash_limit_yaw = 0;
    pidProfile->adrc.tdHz = 50;
    pidInitConfig(pidProfile);

    // Prime armed epoch and liftoff so ground wc blend does not alter kp.
    pidController(pidProfile, 3000000);
    pidRuntime.adrc.liftoff = true;
    pidRuntime.adrc.wcBlend = 1.0f;

    const timeUs_t crashTimeUs = 3100000;
    pidRuntime.inCrashRecoveryMode = true;
    pidRuntime.crashDetectedAtUs = crashTimeUs;
    gyro.gyroADCf[FD_YAW] = 800.0f;
    pidRuntime.adrc.z1[FD_YAW] = 800.0f;
    pidRuntime.adrc.z2[FD_YAW] = 0.0f;
    pidRuntime.adrc.z3[FD_YAW] = 0.0f;
    pidRuntime.adrc.vRef[FD_YAW] = 0.0f;

    const timeUs_t pastDelayUs = crashTimeUs + pidRuntime.crashTimeDelayUs + targetPidLooptime;
    pidController(pidProfile, pastDelayUs);
    EXPECT_FLOAT_EQ(0.0f, pidData[FD_YAW].P);

    // With a positive crash_limit_yaw, P must be bounded by that rate-error limit.
    pidProfile->crash_limit_yaw = 200;
    pidProfile->adrc.tdHz = 0;
    pidInitConfig(pidProfile);
    pidRuntime.adrc.liftoff = true;
    pidRuntime.adrc.wcBlend = 1.0f;
    pidRuntime.inCrashRecoveryMode = true;
    pidRuntime.crashDetectedAtUs = crashTimeUs;
    gyro.gyroADCf[FD_YAW] = 800.0f;
    pidRuntime.adrc.z1[FD_YAW] = 800.0f;
    pidRuntime.adrc.z2[FD_YAW] = 0.0f;
    pidRuntime.adrc.z3[FD_YAW] = 0.0f;
    pidRuntime.adrc.vRef[FD_YAW] = 0.0f;

    pidController(pidProfile, pastDelayUs + targetPidLooptime);
    const float expectedYawP = (pidRuntime.adrc.coefficient[FD_YAW].kp * (-200.0f))
        / (pidRuntime.adrc.coefficient[FD_YAW].b0 * pidRuntime.adrc.b0ThrottleScale);
    EXPECT_NEAR(expectedYawP, pidData[FD_YAW].P, 1.0e-3f);
}

TEST(pidControllerTest, testAdrcYawCrashRecoveryExitDoesNotPolluteTdReference)
{
    prepareCrashRecoveryTest(PID_TYPE_ADRC, PID_CRASH_RECOVERY_ON, false);
    pidProfile->adrc.gyroFilterHz = 0;
    pidProfile->crash_limit_yaw = 0;
    pidProfile->adrc.tdHz = 50;
    pidInitConfig(pidProfile);

    // Prime armed epoch and liftoff.
    pidController(pidProfile, 3000000);
    pidRuntime.adrc.liftoff = true;
    pidRuntime.adrc.wcBlend = 1.0f;

    const timeUs_t crashTimeUs = 3100000;
    pidRuntime.inCrashRecoveryMode = true;
    pidRuntime.crashDetectedAtUs = crashTimeUs;
    gyro.gyroADCf[FD_YAW] = 800.0f;
    pidRuntime.adrc.z1[FD_YAW] = 800.0f;
    pidRuntime.adrc.z2[FD_YAW] = 0.0f;
    pidRuntime.adrc.z3[FD_YAW] = 0.0f;
    pidRuntime.adrc.vRef[FD_YAW] = 0.0f;

    // Run several yaw crash-recovery loops with zero pilot setpoint; TD vRef must stay at 0
    // rather than tracking the recovery-clamped target (800 dps).
    timeUs_t nowUs = crashTimeUs + pidRuntime.crashTimeDelayUs + targetPidLooptime;
    for (int i = 0; i < 5; ++i) {
        pidController(pidProfile, nowUs);
        EXPECT_TRUE(crashRecoveryModeActive());
        EXPECT_FLOAT_EQ(0.0f, pidData[FD_YAW].P);
        EXPECT_FLOAT_EQ(0.0f, pidRuntime.adrc.vRef[FD_YAW]);
        nowUs += targetPidLooptime;
    }

    // Exit crash recovery with zero gyro and zero pilot setpoint; TD vRef must stay at 0 and
    // yaw P must match the observer-only term (-kp * z1 / b0) with no reference-driven transient.
    simulatedMotorMixRange = 0.0f;
    gyro.gyroADCf[FD_YAW] = 0.0f;
    pidController(pidProfile, nowUs);
    EXPECT_FALSE(crashRecoveryModeActive());
    EXPECT_FLOAT_EQ(0.0f, pidRuntime.adrc.vRef[FD_YAW]);
    const float b0Yaw = pidRuntime.adrc.coefficient[FD_YAW].b0 * pidRuntime.adrc.b0ThrottleScale;
    const float expectedExitP = (pidRuntime.adrc.coefficient[FD_YAW].kp * (-pidRuntime.adrc.z1[FD_YAW])) / b0Yaw;
    EXPECT_NEAR(expectedExitP, pidData[FD_YAW].P, 1.0e-3f);

    nowUs += targetPidLooptime;
    pidController(pidProfile, nowUs);
    EXPECT_FLOAT_EQ(0.0f, pidRuntime.adrc.vRef[FD_YAW]);
    const float b0YawNext = pidRuntime.adrc.coefficient[FD_YAW].b0 * pidRuntime.adrc.b0ThrottleScale;
    const float expectedNextP = (pidRuntime.adrc.coefficient[FD_YAW].kp * (-pidRuntime.adrc.z1[FD_YAW])) / b0YawNext;
    EXPECT_NEAR(expectedNextP, pidData[FD_YAW].P, 1.0e-3f);
}

#ifdef USE_YAW_SPIN_RECOVERY
TEST(pidControllerTest, testAdrcYawSpinRecoveryExitKeepsDisturbanceItermBumpless)
{
    resetTest();

    pidProfile->pid_type = PID_TYPE_ADRC;
    pidProfile->adrc.gyroFilterHz = 0;
    pidProfile->adrc.sigmaDecay = 0;
    pidInitConfig(pidProfile);

    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);
    simulatedThrottle = pidProfile->adrc.hoverThrottlePercent * 0.01f;

    // Prime the armed epoch before seeding recovery state so the first armed loop's
    // disarm->arm transition does not wipe lastOutput/z3/liftoff when this test runs alone.
    pidController(pidProfile, currentTestTime());

    const float recoveryOutput[XYZ_AXIS_COUNT] = { 100.0f, -125.0f, 150.0f };
    for (int axis = FD_ROLL; axis <= FD_YAW; ++axis) {
        gyro.gyroADCf[axis] = 0.0f;
        adrcResetState(&pidRuntime.adrc, axis);
        pidRuntime.adrc.z3[axis] = ((axis == FD_YAW) ? pidProfile->pidSumLimitYaw : pidProfile->pidSumLimit)
            * pidRuntime.adrc.coefficient[axis].b0;
        pidRuntime.adrc.lastOutput[axis] = recoveryOutput[axis];
    }
    pidRuntime.adrc.liftoff = true;

    // A saturated disturbance estimate must be removed before the active recovery observer step;
    // otherwise stale z3 enters z2 once even though the published I term is zeroed afterwards.
    simulatedYawSpinDetected = true;
    pidController(pidProfile, currentTestTime());
    for (int axis = FD_ROLL; axis <= FD_YAW; ++axis) {
        const float expectedZ2 = pidRuntime.dT * pidRuntime.adrc.coefficient[axis].b0 * recoveryOutput[axis];
        EXPECT_FLOAT_EQ(0.0f, pidRuntime.adrc.z3[axis]);
        EXPECT_FLOAT_EQ(0.0f, pidData[axis].I);
        EXPECT_NEAR(expectedZ2, pidRuntime.adrc.z2[axis], 1.0e-3f);
        EXPECT_FLOAT_EQ(recoveryOutput[axis], pidRuntime.adrc.lastOutput[axis]);
        EXPECT_FLOAT_EQ(pidData[axis].P + pidData[axis].D + pidData[axis].F + pidData[axis].S,
            pidData[axis].Sum);
    }

    // Hold disturbance I at zero for the first loop after detection clears. Deliberately move
    // the gyro now so this loop would create fresh z3 without the one-loop exit guard.
    const float recoveryExitGyro[XYZ_AXIS_COUNT] = { 10.0f, -12.0f, 8.0f };
    for (int axis = FD_ROLL; axis <= FD_YAW; ++axis) {
        gyro.gyroADCf[axis] = recoveryExitGyro[axis];
    }
    simulatedYawSpinDetected = false;
    pidController(pidProfile, currentTestTime());
    for (int axis = FD_ROLL; axis <= FD_YAW; ++axis) {
        EXPECT_TRUE(std::isfinite(pidRuntime.adrc.z1[axis]));
        EXPECT_TRUE(std::isfinite(pidRuntime.adrc.z2[axis]));
        EXPECT_FLOAT_EQ(0.0f, pidRuntime.adrc.z3[axis]);
        EXPECT_FLOAT_EQ(0.0f, pidData[axis].I);
        EXPECT_FLOAT_EQ(recoveryOutput[axis], pidRuntime.adrc.lastOutput[axis]);
        EXPECT_FLOAT_EQ(pidData[axis].P + pidData[axis].D + pidData[axis].F + pidData[axis].S,
            pidData[axis].Sum);
    }

    // The next clean loop may resume disturbance estimation from zero.
    pidController(pidProfile, currentTestTime());
    for (int axis = FD_ROLL; axis <= FD_YAW; ++axis) {
        EXPECT_NE(0.0f, pidRuntime.adrc.z3[axis]);
        EXPECT_NE(0.0f, pidData[axis].I);
        EXPECT_TRUE(std::isfinite(pidRuntime.adrc.z3[axis]));
        EXPECT_TRUE(std::isfinite(pidRuntime.adrc.lastOutput[axis]));
    }
}
#endif

TEST(pidControllerTest, testAdrcArmTransitionStartsFreshEpoch)
{
    resetTest();

    pidProfile->pid_type = PID_TYPE_ADRC;
    pidProfile->adrc.gyroFilterHz = 0;
    pidProfile->adrc.sigmaDecay = 0;
    pidInitConfig(pidProfile);

    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);
    for (int axis = FD_ROLL; axis <= FD_YAW; ++axis) {
        gyro.gyroADCf[axis] = 0.0f;
    }

    // Arm cycle 1: open the gate via the throttle condition, then land carrying a stale
    // disturbance estimate (the post-landing ground-contact windup measured in flight).
    simulatedThrottle = simulatedCommandedThrottle = 0.6f;
    pidController(pidProfile, currentTestTime());
    EXPECT_TRUE(pidRuntime.adrc.liftoff);
    pidRuntime.adrc.z3[FD_ROLL] = 100000.0f;

    // Disarm. With the stock default pid_at_min_throttle = ON, pidStabilisationEnabled stays true
    // while disarmed, so the stabilisation-disabled reset branch must not be relied on here.
    DISABLE_ARMING_FLAG(ARMED);
    simulatedThrottle = simulatedCommandedThrottle = 0.0f;
    pidController(pidProfile, currentTestTime());

    // Re-arm: a fresh epoch must begin - gate closed, no inherited disturbance trim. Fails on the
    // pre-ADRC-017 code, where the gate and z3 survive the disarm into the next arm cycle.
    ENABLE_ARMING_FLAG(ARMED);
    pidController(pidProfile, currentTestTime());
    EXPECT_FALSE(pidRuntime.adrc.liftoff);
    EXPECT_NEAR(0.0f, pidRuntime.adrc.z3[FD_ROLL], 1.0f);
}

TEST(pidControllerTest, testClassicCrashDetectionStillRequiresClassicD)
{
    prepareCrashRecoveryTest(PID_TYPE_CLASSIC, PID_CRASH_RECOVERY_ON, false);

    triggerRollCrash();

    EXPECT_FALSE(crashRecoveryModeActive());
}
#endif

TEST(pidControllerTest, testFeedForward)
// NOTE: THIS DOES NOT TEST THE FEEDFORWARD CALCULATIONS, which are now in rc.c, and return setpointDelta
// This test only validates the feedforward value calculated in pid.c for a given simulated setpointDelta
{
    resetTest();
    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);

    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].F);
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].F);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].F);

    // Move the sticks fully
    setStickPosition(FD_ROLL, 1.0f);
    setStickPosition(FD_PITCH, -1.0f);
    setStickPosition(FD_YAW, -1.0f);

    pidController(pidProfile, currentTestTime());

    EXPECT_NEAR(17.86, pidData[FD_ROLL].F, calculateTolerance(17.86));
    EXPECT_NEAR(-16.49, pidData[FD_PITCH].F, calculateTolerance(-16.49));
    EXPECT_NEAR(-16.49, pidData[FD_YAW].F, calculateTolerance(-16.49));

    // Bring sticks back to half way
    setStickPosition(FD_ROLL, 0.5f);
    setStickPosition(FD_PITCH, -0.5f);
    setStickPosition(FD_YAW, -0.5f);

    pidController(pidProfile, currentTestTime());

    EXPECT_NEAR(-8.93, pidData[FD_ROLL].F, calculateTolerance(-8.93));
    EXPECT_NEAR(8.24, pidData[FD_PITCH].F, calculateTolerance(8.24));
    EXPECT_NEAR(8.24, pidData[FD_YAW].F, calculateTolerance(8.24));

    // Bring sticks back to two tenths out
    setStickPosition(FD_ROLL, 0.2f);
    setStickPosition(FD_PITCH, -0.2f);
    setStickPosition(FD_YAW, -0.2f);

    pidController(pidProfile, currentTestTime());

    EXPECT_NEAR(-5.36, pidData[FD_ROLL].F, calculateTolerance(-5.36));
    EXPECT_NEAR(4.95, pidData[FD_PITCH].F, calculateTolerance(4.95));
    EXPECT_NEAR(4.95, pidData[FD_YAW].F, calculateTolerance(4.95));

    // Bring sticks back to one tenth out, to give a difference of 0.1
    setStickPosition(FD_ROLL, 0.1f);
    setStickPosition(FD_PITCH, -0.1f);
    setStickPosition(FD_YAW, -0.1f);

    pidController(pidProfile, currentTestTime());

    EXPECT_NEAR(-1.79, pidData[FD_ROLL].F, calculateTolerance(-1.79));
    EXPECT_NEAR(1.65, pidData[FD_PITCH].F, calculateTolerance(1.65));
    EXPECT_NEAR(1.65, pidData[FD_YAW].F, calculateTolerance(1.65));

    // Center the sticks, giving the same delta value as before, should return the same feedforward
    setStickPosition(FD_ROLL, 0.0f);
    setStickPosition(FD_PITCH, 0.0f);
    setStickPosition(FD_YAW, 0.0f);

    pidController(pidProfile, currentTestTime());

    EXPECT_NEAR(-1.79, pidData[FD_ROLL].F, calculateTolerance(-1.79));
    EXPECT_NEAR(1.65, pidData[FD_PITCH].F, calculateTolerance(1.65));
    EXPECT_NEAR(1.65, pidData[FD_YAW].F, calculateTolerance(1.65));

    // Keep centered
    setStickPosition(FD_ROLL, 0.0f);
    setStickPosition(FD_PITCH, 0.0f);
    setStickPosition(FD_YAW, 0.0f);

    pidController(pidProfile, currentTestTime());

    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].F);
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].F);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].F);
}

// pidInit() runs from readEEPROM() before rxInit(), so the CRSF check must not depend on rx runtime state
TEST(pidControllerTest, testFeedforwardInterpolateFollowsRxConfig)
{
    resetTest();

    rxConfigMutable()->serialrx_provider = SERIALRX_CRSF;
    pidInit(pidProfile);
    EXPECT_FALSE(pidRuntime.feedforwardInterpolate);

    rxConfigMutable()->serialrx_provider = SERIALRX_SBUS;
    pidInit(pidProfile);
    EXPECT_TRUE(pidRuntime.feedforwardInterpolate);
}

TEST(pidControllerTest, testItermRelax)
{
    resetTest();
    pidProfile->iterm_relax = ITERM_RELAX_RP;
    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);

    pidProfile->iterm_relax_type = ITERM_RELAX_SETPOINT;
    pidInit(pidProfile);

    float itermErrorRate = 0;
    float currentPidSetpoint = 0;
    float gyroRate = 0;

    applyItermRelax(FD_PITCH, 0, gyroRate, &itermErrorRate, &currentPidSetpoint);
    EXPECT_FLOAT_EQ(itermErrorRate, 0);
    itermErrorRate = -10;
    currentPidSetpoint = 10;
    pidData[FD_PITCH].I = 10;

    applyItermRelax(FD_PITCH, pidData[FD_PITCH].I, gyroRate, &itermErrorRate, &currentPidSetpoint);

    EXPECT_NEAR(-8.16, itermErrorRate, calculateTolerance(-8.16));
    currentPidSetpoint += ITERM_RELAX_SETPOINT_THRESHOLD;
    applyItermRelax(FD_PITCH, pidData[FD_PITCH].I, gyroRate, &itermErrorRate, &currentPidSetpoint);
    EXPECT_NEAR(0, itermErrorRate, calculateTolerance(0));
    applyItermRelax(FD_PITCH, pidData[FD_PITCH].I, gyroRate, &itermErrorRate, &currentPidSetpoint);
    EXPECT_NEAR(0, itermErrorRate, calculateTolerance(0));

    pidProfile->iterm_relax_type = ITERM_RELAX_GYRO;
    pidInit(pidProfile);

    currentPidSetpoint = 100;
    applyItermRelax(FD_PITCH, pidData[FD_PITCH].I, gyroRate, &itermErrorRate, &currentPidSetpoint);
    EXPECT_FLOAT_EQ(itermErrorRate, 0);
    gyroRate = 10;
    itermErrorRate = -10;
    applyItermRelax(FD_PITCH, pidData[FD_PITCH].I, gyroRate, &itermErrorRate, &currentPidSetpoint);
    EXPECT_NEAR(7, itermErrorRate, calculateTolerance(7));
    gyroRate += 100;
    applyItermRelax(FD_PITCH, pidData[FD_PITCH].I, gyroRate, &itermErrorRate, &currentPidSetpoint);
    EXPECT_NEAR(-10, itermErrorRate, calculateTolerance(-10));

    pidProfile->iterm_relax = ITERM_RELAX_RP_INC;
    pidInit(pidProfile);

    itermErrorRate = -10;
    pidData[FD_PITCH].I = 10;
    currentPidSetpoint = 10;
    applyItermRelax(FD_PITCH, pidData[FD_PITCH].I, gyroRate, &itermErrorRate, &currentPidSetpoint);
    EXPECT_FLOAT_EQ(itermErrorRate, -10);
    itermErrorRate = 10;
    pidData[FD_PITCH].I = -10;
    applyItermRelax(FD_PITCH, pidData[FD_PITCH].I, gyroRate, &itermErrorRate, &currentPidSetpoint);
    EXPECT_FLOAT_EQ(itermErrorRate, 10);
    itermErrorRate = -10;
    currentPidSetpoint = 10;
    applyItermRelax(FD_PITCH, pidData[FD_PITCH].I, gyroRate, &itermErrorRate, &currentPidSetpoint);
    EXPECT_FLOAT_EQ(itermErrorRate, -100);

    pidProfile->iterm_relax_type = ITERM_RELAX_SETPOINT;
    pidInit(pidProfile);

    itermErrorRate = -10;
    currentPidSetpoint = ITERM_RELAX_SETPOINT_THRESHOLD;
    applyItermRelax(FD_YAW, pidData[FD_YAW].I, gyroRate, &itermErrorRate, &currentPidSetpoint);
    EXPECT_FLOAT_EQ(itermErrorRate, -10);

    pidProfile->iterm_relax = ITERM_RELAX_RPY;
    pidInit(pidProfile);
    applyItermRelax(FD_YAW, pidData[FD_YAW].I, gyroRate, &itermErrorRate, &currentPidSetpoint);
    EXPECT_NEAR(-3.6, itermErrorRate, calculateTolerance(-3.6));
}

// TODO - Add more tests
TEST(pidControllerTest, testDtermFiltering)
{
// TODO
}

TEST(pidControllerTest, testItermRotationHandling)
{
    resetTest();
    pidInit(pidProfile);

    rotateItermAndAxisError();
    EXPECT_FLOAT_EQ(pidData[FD_ROLL].I, 0);
    EXPECT_FLOAT_EQ(pidData[FD_PITCH].I, 0);
    EXPECT_FLOAT_EQ(pidData[FD_YAW].I, 0);

    pidProfile->iterm_rotation = true;
    pidInit(pidProfile);

    rotateItermAndAxisError();
    EXPECT_FLOAT_EQ(pidData[FD_ROLL].I, 0);
    EXPECT_FLOAT_EQ(pidData[FD_PITCH].I, 0);
    EXPECT_FLOAT_EQ(pidData[FD_YAW].I, 0);

    pidData[FD_ROLL].I = 10;
    pidData[FD_PITCH].I = 1000;
    pidData[FD_YAW].I = 1000;
    gyro.gyroADCf[FD_ROLL] = -1000;
    rotateItermAndAxisError();
    EXPECT_FLOAT_EQ(pidData[FD_ROLL].I, 10);
    EXPECT_NEAR(860.37, pidData[FD_PITCH].I, calculateTolerance(860.37));
    EXPECT_NEAR(1139.6, pidData[FD_YAW].I, calculateTolerance(1139.6));

    pidInit(pidProfile);
    pidData[FD_ROLL].I = 10;
    pidData[FD_PITCH].I = 1000;
    pidData[FD_YAW].I = 1000;

    gyro.gyroADCf[FD_ROLL] = -1000;
    rotateItermAndAxisError();
    EXPECT_FLOAT_EQ(pidData[FD_ROLL].I, 10);
    EXPECT_NEAR(860.37, pidData[FD_PITCH].I, calculateTolerance(860.37));
    EXPECT_NEAR(1139.6, pidData[FD_YAW].I, calculateTolerance(1139.6));
}

TEST(pidControllerTest, testLaunchControl)
{
    // The launchControlGain is indirectly tested since when launch control is active the
    // the gain overrides the PID settings. If the logic to use launchControlGain wasn't
    // working then any I calculations would be incorrect.

    resetTest();
    unitLaunchControlActive = true;
    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);

    // test that feedforward and D are disabled (always zero) when launch control is active
    // set initial state
    pidController(pidProfile, currentTestTime());

    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].F);
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].F);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].F);
    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].D);
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].D);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].D);

    // Move the sticks to induce feedforward
    setStickPosition(FD_ROLL, 0.5f);
    setStickPosition(FD_PITCH, -0.5f);
    setStickPosition(FD_YAW, -0.5f);

    // add gyro activity to induce D
    gyro.gyroADCf[FD_ROLL] = -1000;
    gyro.gyroADCf[FD_PITCH] = 1000;
    gyro.gyroADCf[FD_YAW] = -1000;

    pidController(pidProfile, currentTestTime());

    // validate that feedforwad is still 0
    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].F);
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].F);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].F);

    // validate that D is still 0
    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].D);
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].D);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].D);

    // test NORMAL mode - expect P/I on roll and pitch, P on yaw but I == 0
    unitLaunchControlMode = LAUNCH_CONTROL_MODE_NORMAL;
    resetTest();
    unitLaunchControlActive = true;
    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);

    pidController(pidProfile, currentTestTime());

    gyro.gyroADCf[FD_ROLL] = -20;
    gyro.gyroADCf[FD_PITCH] = 20;
    gyro.gyroADCf[FD_YAW] = -20;
    pidController(pidProfile, currentTestTime());

    EXPECT_NEAR(25.62,  pidData[FD_ROLL].P,  calculateTolerance(25.62));
    EXPECT_NEAR(1.56,   pidData[FD_ROLL].I,  calculateTolerance(1.56));
    EXPECT_NEAR(-37.15, pidData[FD_PITCH].P, calculateTolerance(-37.15));
    EXPECT_NEAR(-1.56,  pidData[FD_PITCH].I, calculateTolerance(-1.56));
    EXPECT_NEAR(44.84,  pidData[FD_YAW].P,   calculateTolerance(44.84));
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].I);

    // test PITCHONLY mode - expect P/I only on pitch; I cannot go negative
    unitLaunchControlMode = LAUNCH_CONTROL_MODE_PITCHONLY;
    resetTest();
    unitLaunchControlActive = true;
    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);

    pidController(pidProfile, currentTestTime());

    // first test that pitch I is prevented from going negative
    gyro.gyroADCf[FD_ROLL] = 0;
    gyro.gyroADCf[FD_PITCH] = 20;
    gyro.gyroADCf[FD_YAW] = 0;
    pidController(pidProfile, currentTestTime());

    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].I);

    gyro.gyroADCf[FD_ROLL] = 20;
    gyro.gyroADCf[FD_PITCH] = -20;
    gyro.gyroADCf[FD_YAW] = 20;
    pidController(pidProfile, currentTestTime());

    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].P);
    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].I);
    EXPECT_NEAR(37.15, pidData[FD_PITCH].P, calculateTolerance(37.15));
    EXPECT_NEAR(1.56,  pidData[FD_PITCH].I, calculateTolerance(1.56));
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].P);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].I);

    // test FULL mode - expect P/I on all axes
    unitLaunchControlMode = LAUNCH_CONTROL_MODE_FULL;
    resetTest();
    unitLaunchControlActive = true;
    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);

    pidController(pidProfile, currentTestTime());

    gyro.gyroADCf[FD_ROLL] = -20;
    gyro.gyroADCf[FD_PITCH] = 20;
    gyro.gyroADCf[FD_YAW] = -20;
    pidController(pidProfile, currentTestTime());

    EXPECT_NEAR(25.62,  pidData[FD_ROLL].P,  calculateTolerance(25.62));
    EXPECT_NEAR(1.56,   pidData[FD_ROLL].I,  calculateTolerance(1.56));
    EXPECT_NEAR(-37.15, pidData[FD_PITCH].P, calculateTolerance(-37.15));
    EXPECT_NEAR(-1.56,  pidData[FD_PITCH].I, calculateTolerance(-1.56));
    EXPECT_NEAR(44.84,  pidData[FD_YAW].P,   calculateTolerance(44.84));
    EXPECT_NEAR(1.56,   pidData[FD_YAW].I,  calculateTolerance(1.56));
}

#ifdef USE_LAUNCH_CONTROL
TEST(pidControllerTest, testAdrcLaunchControlPitchOnlySuppressesDAndRollYawSums)
{
    unitLaunchControlMode = LAUNCH_CONTROL_MODE_PITCHONLY;
    resetTest();

    pidProfile->pid_type = PID_TYPE_ADRC;
    pidProfile->adrc.gyroFilterHz = 0;
    pidInitConfig(pidProfile);

    unitLaunchControlActive = true;
    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);

    // Prime the armed epoch with zero gyro.
    pidController(pidProfile, currentTestTime());

    // Induce roll, pitch, and yaw gyro rate changes (so ADRC ESO z2 is non-zero on all axes)
    // and stick deflection; launch control must suppress D on all axes and keep roll/yaw Sum at 0.
    setStickPosition(FD_ROLL, 0.5f);
    setStickPosition(FD_PITCH, -0.5f);
    setStickPosition(FD_YAW, -0.5f);
    gyro.gyroADCf[FD_ROLL] = -200.0f;
    gyro.gyroADCf[FD_PITCH] = -200.0f;
    gyro.gyroADCf[FD_YAW] = 200.0f;

    pidController(pidProfile, currentTestTime());

    EXPECT_NE(0.0f, pidRuntime.adrc.z2[FD_ROLL]);
    EXPECT_NE(0.0f, pidRuntime.adrc.z2[FD_PITCH]);
    EXPECT_NE(0.0f, pidRuntime.adrc.z2[FD_YAW]);

    EXPECT_FLOAT_EQ(0.0f, pidData[FD_ROLL].D);
    EXPECT_FLOAT_EQ(0.0f, pidData[FD_PITCH].D);
    EXPECT_FLOAT_EQ(0.0f, pidData[FD_YAW].D);
    EXPECT_FLOAT_EQ(0.0f, pidData[FD_ROLL].F);
    EXPECT_FLOAT_EQ(0.0f, pidData[FD_PITCH].F);
    EXPECT_FLOAT_EQ(0.0f, pidData[FD_YAW].F);

    EXPECT_FLOAT_EQ(0.0f, pidData[FD_ROLL].Sum);
    EXPECT_FLOAT_EQ(0.0f, pidData[FD_YAW].Sum);
    EXPECT_NE(0.0f, pidData[FD_PITCH].Sum);
}
#endif

TEST(pidControllerTest, testTpaClassic)
{
    resetTest();

    pidProfile->tpa_curve_type = TPA_CURVE_CLASSIC;
    pidProfile->tpa_rate = 30;
    pidProfile->tpa_breakpoint = 1600;
    pidProfile->tpa_low_rate = -50;
    pidProfile->tpa_low_breakpoint = 1200;
    pidProfile->tpa_low_always = 1;

    pidInit(pidProfile);

    pidUpdateTpaFactor(0.0f);
    EXPECT_FLOAT_EQ(1.5f, pidRuntime.tpaFactor);

    pidUpdateTpaFactor(0.1f);
    EXPECT_FLOAT_EQ(1.25f, pidRuntime.tpaFactor);

    pidUpdateTpaFactor(0.2f);
    EXPECT_FLOAT_EQ(1.0f, pidRuntime.tpaFactor);

    pidUpdateTpaFactor(0.6f);
    EXPECT_FLOAT_EQ(1.0f, pidRuntime.tpaFactor);

    pidUpdateTpaFactor(0.8f);
    EXPECT_FLOAT_EQ(0.85f, pidRuntime.tpaFactor);

    pidUpdateTpaFactor(1.0f);
    EXPECT_FLOAT_EQ(0.7f, pidRuntime.tpaFactor);


    pidProfile->tpa_curve_type = TPA_CURVE_CLASSIC;
    pidProfile->tpa_rate = 30;
    pidProfile->tpa_breakpoint = 1600;
    pidProfile->tpa_low_rate = -50;
    pidProfile->tpa_low_breakpoint = 1000;
    pidProfile->tpa_low_always = 1;

    pidInit(pidProfile);

    pidUpdateTpaFactor(0.0f);
    EXPECT_FLOAT_EQ(1.0f, pidRuntime.tpaFactor);

    pidUpdateTpaFactor(0.1f);
    EXPECT_FLOAT_EQ(1.0f, pidRuntime.tpaFactor);

    pidUpdateTpaFactor(0.2f);
    EXPECT_FLOAT_EQ(1.0f, pidRuntime.tpaFactor);

    pidUpdateTpaFactor(0.6f);
    EXPECT_FLOAT_EQ(1.0f, pidRuntime.tpaFactor);

    pidUpdateTpaFactor(0.8f);
    EXPECT_FLOAT_EQ(0.85f, pidRuntime.tpaFactor);

    pidUpdateTpaFactor(1.0f);
    EXPECT_FLOAT_EQ(0.7f, pidRuntime.tpaFactor);
}

TEST(pidControllerTest, testTpaHyperbolic)
{
    resetTest();

    // curve sligly down - edge case where internal expo -> inf
    pidProfile->tpa_curve_type = TPA_CURVE_HYPERBOLIC;
    pidProfile->tpa_curve_pid_thr100 = 50;
    pidProfile->tpa_curve_pid_thr0 = 500;
    pidProfile->tpa_curve_expo = 10;
    pidProfile->tpa_curve_stall_throttle = 30;

    pidInit(pidProfile);

    pidUpdateTpaFactor(0.0f);
    EXPECT_FLOAT_EQ(5.0f, pidRuntime.tpaFactor);

    pidUpdateTpaFactor(0.15f);
    EXPECT_FLOAT_EQ(5.0f, pidRuntime.tpaFactor);

    pidUpdateTpaFactor(0.5);
    EXPECT_NEAR(2.588f, pidRuntime.tpaFactor, 0.01f);

    pidUpdateTpaFactor(0.9);
    EXPECT_NEAR(0.693f, pidRuntime.tpaFactor, 0.01f);

    pidUpdateTpaFactor(1.0);
    EXPECT_NEAR(0.5f, pidRuntime.tpaFactor, 0.01f);

    // linear curve
    pidProfile->tpa_curve_type = TPA_CURVE_HYPERBOLIC;
    pidProfile->tpa_curve_pid_thr100 = 10;
    pidProfile->tpa_curve_pid_thr0 = 300;
    pidProfile->tpa_curve_expo = 0;
    pidProfile->tpa_curve_stall_throttle = 0;

    pidInit(pidProfile);

    pidUpdateTpaFactor(0.0f);
    EXPECT_FLOAT_EQ(3.0f, pidRuntime.tpaFactor);

    pidUpdateTpaFactor(0.15f);
    EXPECT_NEAR(2.565f, pidRuntime.tpaFactor, 0.01f);

    pidUpdateTpaFactor(0.5);
    EXPECT_NEAR(1.550f, pidRuntime.tpaFactor, 0.01f);

    pidUpdateTpaFactor(0.9);
    EXPECT_NEAR(0.390f, pidRuntime.tpaFactor, 0.01f);

    pidUpdateTpaFactor(1.0);
    EXPECT_NEAR(0.1f, pidRuntime.tpaFactor, 0.01f);

    // curve bends up
    pidProfile->tpa_curve_type = TPA_CURVE_HYPERBOLIC;
    pidProfile->tpa_curve_pid_thr100 = 60;
    pidProfile->tpa_curve_pid_thr0 = 1000;
    pidProfile->tpa_curve_expo = -50;
    pidProfile->tpa_curve_stall_throttle = 40;

    pidInit(pidProfile);

    pidUpdateTpaFactor(0.0f);
    EXPECT_FLOAT_EQ(10.0f, pidRuntime.tpaFactor);

    pidUpdateTpaFactor(0.15f);
    EXPECT_NEAR(10.0f, pidRuntime.tpaFactor, 0.01f);

    pidUpdateTpaFactor(0.5);
    EXPECT_NEAR(9.700f, pidRuntime.tpaFactor, 0.01f);

    pidUpdateTpaFactor(0.9);
    EXPECT_NEAR(7.364f, pidRuntime.tpaFactor, 0.01f);

    pidUpdateTpaFactor(1.0);
    EXPECT_NEAR(0.625f, pidRuntime.tpaFactor, 0.01f);

    // curve bends down
    pidProfile->tpa_curve_type = TPA_CURVE_HYPERBOLIC;
    pidProfile->tpa_curve_pid_thr100 = 90;
    pidProfile->tpa_curve_pid_thr0 = 250;
    pidProfile->tpa_curve_expo = 60;
    pidProfile->tpa_curve_stall_throttle = 60;

    pidInit(pidProfile);

    pidUpdateTpaFactor(0.0f);
    EXPECT_FLOAT_EQ(2.5f, pidRuntime.tpaFactor);

    pidUpdateTpaFactor(0.15f);
    EXPECT_NEAR(2.5f, pidRuntime.tpaFactor, 0.01f);

    pidUpdateTpaFactor(0.5);
    EXPECT_NEAR(2.5f, pidRuntime.tpaFactor, 0.01f);

    pidUpdateTpaFactor(0.9);
    EXPECT_NEAR(0.954f, pidRuntime.tpaFactor, 0.01f);

    pidUpdateTpaFactor(1.0);
    EXPECT_NEAR(0.9f, pidRuntime.tpaFactor, 0.01f);
}

TEST(pidControllerTest, testAdrcStateResetsOnDisarmedControlLawChange)
{
    resetTest();
    ASSERT_FALSE(ARMING_FLAG(ARMED));

    pidProfile->pid_type = PID_TYPE_ADRC;
    gyro.gyroADCf[FD_ROLL] = 300.0f;
    pidInitConfig(pidProfile);
    EXPECT_FLOAT_EQ(300.0f, pidRuntime.adrc.z1[FD_ROLL]);
    EXPECT_FALSE(pidRuntime.adrc.liftoff);

    // Stock stick/MSP profile selection is disarmed. Define that supported configuration
    // transition explicitly: neither controller may inherit the other's integrator/output state.
    pidData[FD_ROLL].I = 75.0f;
    pidRuntime.adrc.z3[FD_ROLL] = 12345.0f;
    pidRuntime.adrc.lastOutput[FD_ROLL] = 400.0f;
    pidRuntime.adrc.liftoff = true;

    pidProfile->pid_type = PID_TYPE_CLASSIC;
    pidInitConfig(pidProfile);
    EXPECT_FLOAT_EQ(0.0f, pidData[FD_ROLL].I);
    EXPECT_FLOAT_EQ(0.0f, pidRuntime.adrc.z3[FD_ROLL]);
    EXPECT_FLOAT_EQ(0.0f, pidRuntime.adrc.lastOutput[FD_ROLL]);
    EXPECT_FALSE(pidRuntime.adrc.liftoff);

    gyro.gyroADCf[FD_ROLL] = 900.0f;

    // Selecting ADRC again while disarmed prepares the next arming epoch from the current gyro;
    // this is configuration hygiene, not a promise of unsupported in-flight profile handover.
    pidProfile->pid_type = PID_TYPE_ADRC;
    pidInitConfig(pidProfile);
    EXPECT_FLOAT_EQ(900.0f, pidRuntime.adrc.z1[FD_ROLL]);
    EXPECT_FLOAT_EQ(0.0f, pidRuntime.adrc.z2[FD_ROLL]);
    EXPECT_FLOAT_EQ(0.0f, pidRuntime.adrc.z3[FD_ROLL]);
    EXPECT_FLOAT_EQ(0.0f, pidRuntime.adrc.lastOutput[FD_ROLL]);
    EXPECT_FALSE(pidRuntime.adrc.liftoff);
}

TEST(pidControllerTest, testAdrcEsoNotReseedOnRepeatedInitUnderSameType)
{
    resetTest();

    pidProfile->pid_type = PID_TYPE_ADRC;
    gyro.gyroADCf[FD_ROLL] = 300.0f;
    pidInitConfig(pidProfile);
    EXPECT_FLOAT_EQ(300.0f, pidRuntime.adrc.z1[FD_ROLL]);

    // Adjustment ranges call pidInitConfig() while ADRC stays active. The z3 disturbance/trim
    // estimate must survive, and z1 must not be force-seeded again either - only a genuine
    // control-law configuration change should reset controller memory.
    ENABLE_ARMING_FLAG(ARMED);
    pidRuntime.adrc.liftoff = true;
    pidRuntime.adrc.z3[FD_ROLL] = 12345.0f;
    gyro.gyroADCf[FD_ROLL] = 900.0f;
    pidInitConfig(pidProfile); // pid_type unchanged - must be a no-op for the ESO state

    EXPECT_FLOAT_EQ(12345.0f, pidRuntime.adrc.z3[FD_ROLL]);
    EXPECT_FLOAT_EQ(300.0f, pidRuntime.adrc.z1[FD_ROLL]);
    EXPECT_TRUE(pidRuntime.adrc.liftoff);
}

TEST(pidControllerTest, testAdrcCrashFlipHoldsControllerResetThroughAutoRearm)
{
    resetTest();

    pidProfile->pid_type = PID_TYPE_ADRC;
    pidProfile->iterm_relax = ITERM_RELAX_OFF;
    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        // Isolate the ADRC transition from the independent feedforward path.
        pidProfile->pid[axis].F = 0;
    }
    pidInitConfig(pidProfile);
    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);

    unitCrashFlipModeActive = true;
    simulatedThrottle = 0.0f; // mixTable() publishes zero collective authority in Crash Flip.
    pidRuntime.adrc.liftoff = true;
    pidRuntime.adrc.gyroActiveS = 1.0f;

    const float crashFlipGyro[XYZ_AXIS_COUNT] = { 600.0f, -450.0f, 0.0f };
    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        const float sumLimit = axis == FD_YAW ? pidProfile->pidSumLimitYaw : pidProfile->pidSumLimit;
        gyro.gyroADCf[axis] = crashFlipGyro[axis];
        simulatedSetpointRate[axis] = -crashFlipGyro[axis];
        pidData[axis].Sum = 2.0f * sumLimit;
        pidRuntime.adrc.z1[axis] = -crashFlipGyro[axis];
        pidRuntime.adrc.z2[axis] = 50000.0f;
        pidRuntime.adrc.z3[axis] = sumLimit * pidRuntime.adrc.coefficient[axis].b0;
        pidRuntime.adrc.lastOutput[axis] = sumLimit;
    }

    // Six test loops exceed the 25 ms gyro liftoff hold. Turtle-mode rotation must neither open
    // the ADRC gate nor retain the saturated control/observer state while the mixer owns motors.
    for (int loop = 0; loop < 6; loop++) {
        pidController(pidProfile, currentTestTime());

        for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
            EXPECT_FLOAT_EQ(0.0f, pidData[axis].P);
            EXPECT_FLOAT_EQ(0.0f, pidData[axis].I);
            EXPECT_FLOAT_EQ(0.0f, pidData[axis].D);
            EXPECT_FLOAT_EQ(0.0f, pidData[axis].F);
            EXPECT_FLOAT_EQ(0.0f, pidData[axis].S);
            EXPECT_FLOAT_EQ(0.0f, pidData[axis].Sum);
            EXPECT_FLOAT_EQ(crashFlipGyro[axis], pidRuntime.adrc.z1[axis]);
            EXPECT_FLOAT_EQ(0.0f, pidRuntime.adrc.z2[axis]);
            EXPECT_FLOAT_EQ(0.0f, pidRuntime.adrc.z3[axis]);
            EXPECT_FLOAT_EQ(0.0f, pidRuntime.adrc.lastOutput[axis]);
        }
        EXPECT_FALSE(pidRuntime.adrc.liftoff);
        EXPECT_FLOAT_EQ(0.0f, pidRuntime.adrc.gyroActiveS);
    }

    // Auto-rearm exits Crash Flip without a disarm. With the pilot command matched to the current
    // rate, the first normal loop must start from the last clean gyro-seeded state, not turtle state.
    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        simulatedPrevSetpointRate[axis] = crashFlipGyro[axis];
        simulatedSetpointRate[axis] = crashFlipGyro[axis];
    }
    unitCrashFlipModeActive = false;
    pidController(pidProfile, currentTestTime());

    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        SCOPED_TRACE(axis);
        EXPECT_FLOAT_EQ(0.0f, pidData[axis].P);
        EXPECT_FLOAT_EQ(0.0f, pidData[axis].I);
        EXPECT_FLOAT_EQ(0.0f, pidData[axis].D);
        EXPECT_FLOAT_EQ(0.0f, pidData[axis].F);
        EXPECT_FLOAT_EQ(0.0f, pidData[axis].S);
        EXPECT_FLOAT_EQ(0.0f, pidData[axis].Sum);
        EXPECT_FLOAT_EQ(crashFlipGyro[axis], pidRuntime.adrc.z1[axis]);
        EXPECT_FLOAT_EQ(0.0f, pidRuntime.adrc.z2[axis]);
        EXPECT_FLOAT_EQ(0.0f, pidRuntime.adrc.z3[axis]);
        EXPECT_FLOAT_EQ(0.0f, pidRuntime.adrc.lastOutput[axis]);
    }
    EXPECT_FALSE(pidRuntime.adrc.liftoff);
}

TEST(pidControllerTest, testClassicPidStillRunsDuringCrashFlip)
{
    resetTest();
    ASSERT_EQ(PID_TYPE_CLASSIC, pidProfile->pid_type);

    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);
    unitCrashFlipModeActive = true;
    simulatedSetpointRate[FD_ROLL] = 500.0f;

    pidController(pidProfile, currentTestTime());

    EXPECT_NE(0.0f, pidData[FD_ROLL].P);
    EXPECT_NE(0.0f, pidData[FD_ROLL].Sum);
}

TEST(pidControllerTest, testAdrcAppliedOutputUsesMixerAuthorityAndAxisLimits)
{
    resetTest();

    pidProfile->pid_type = PID_TYPE_ADRC;
    pidInitConfig(pidProfile);
    pidData[FD_ROLL].Sum = 800.0f;
    pidData[FD_PITCH].Sum = -800.0f;
    pidData[FD_YAW].Sum = 600.0f;

    pidUpdateAdrcAppliedOutput(pidProfile, 0.5f, pidProfile->pidSumLimitYaw);

    // The proportional mixer scale (0.5 here) must NOT be multiplied into the feedback: b0 is
    // flight-calibrated with the mixer's proportional normalization inside the loop, and feeding
    // scale*u re-defines b0 and over-gains the loop by 1/scale at low throttle (flight-measured
    // 24-26 Hz limit cycle, A/B 2026-07-12). Positive scale only means "the command was applied".
    EXPECT_FLOAT_EQ(500.0f, pidRuntime.adrc.lastOutput[FD_ROLL]);
    EXPECT_FLOAT_EQ(-500.0f, pidRuntime.adrc.lastOutput[FD_PITCH]);
    EXPECT_FLOAT_EQ(400.0f, pidRuntime.adrc.lastOutput[FD_YAW]);

    // Yaw-spin recovery raises the mixer clamp to PIDSUM_LIMIT_MAX. Feed the same effective
    // limit back to the observer instead of silently clipping at the profile's normal yaw limit.
    pidData[FD_YAW].Sum = 900.0f;
    pidUpdateAdrcAppliedOutput(pidProfile, 0.5f, PIDSUM_LIMIT_MAX);
    EXPECT_FLOAT_EQ(900.0f, pidRuntime.adrc.lastOutput[FD_YAW]);
}

TEST(pidControllerTest, testAdrcSaturatedAppliedOutputFeedsNextObserverStep)
{
    resetTest();

    pidProfile->pid_type = PID_TYPE_ADRC;
    pidInitConfig(pidProfile);
    pidRuntime.adrc.liftoff = true;
    pidRuntime.adrc.b0ThrottleScale = 1.0f;
    pidData[FD_ROLL].Sum = 800.0f;

    pidUpdateAdrcAppliedOutput(pidProfile, 0.5f, pidProfile->pidSumLimitYaw);

    const float expectedAppliedOutput = 500.0f;
    ASSERT_FLOAT_EQ(expectedAppliedOutput, pidRuntime.adrc.lastOutput[FD_ROLL]);
    const float z2Before = pidRuntime.adrc.z2[FD_ROLL];
    const float expectedZ2 = z2Before + pidRuntime.dT
        * pidRuntime.adrc.coefficient[FD_ROLL].b0 * expectedAppliedOutput;

    adrcApplyControl(&pidRuntime.adrc, FD_ROLL, 0.0f, 0.0f, pidRuntime.dT, pidProfile->pidSumLimit);

    EXPECT_NEAR(expectedZ2, pidRuntime.adrc.z2[FD_ROLL], 1.0e-3f);
}

TEST(pidControllerTest, testAdrcAppliedOutputRejectsInvalidScaleAndClassicProfiles)
{
    resetTest();

    pidProfile->pid_type = PID_TYPE_ADRC;
    pidInitConfig(pidProfile);
    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        pidData[axis].Sum = 100.0f;
    }

    pidUpdateAdrcAppliedOutput(pidProfile, -1.0f, pidProfile->pidSumLimitYaw);
    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        EXPECT_FLOAT_EQ(0.0f, pidRuntime.adrc.lastOutput[axis]);
        pidRuntime.adrc.lastOutput[axis] = 42.0f;
    }

    pidUpdateAdrcAppliedOutput(pidProfile, NAN, pidProfile->pidSumLimitYaw);
    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        EXPECT_FLOAT_EQ(0.0f, pidRuntime.adrc.lastOutput[axis]);
        pidRuntime.adrc.lastOutput[axis] = 42.0f;
    }

    pidProfile->pid_type = PID_TYPE_CLASSIC;
    pidUpdateAdrcAppliedOutput(pidProfile, 0.5f, pidProfile->pidSumLimitYaw);
    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        EXPECT_FLOAT_EQ(42.0f, pidRuntime.adrc.lastOutput[axis]);
    }
}

// ADRC-030: the ground-wc fields must stay the trailing bytes of pidProfile_t so a PG version 13
// (Ordering only. This is NOT a migration guarantee: pidProfiles is a PG array, see PidProfilesPgVersion below.)
// pidProfiles is one PG array restored by a single memcpy, so a blob written with a different element size must
// not be loaded at all. The PR line is at version 2 (see pid.c); version-13 blobs (b10.1, b11-exp2..exp8), version-14 blobs (the b11 tester
// build, which still had adrc_zeta_*) and version-15 blobs (the PR head and mp1/mp2 before upstream #15546 grew the element) have to
// leave the defaults in place instead of loading mis-strided.
extern "C" {
    extern const pgRegistry_t pidProfiles_Registry;
}
TEST(pidProfileLayoutTest, PidProfilesPgVersionRejectsOlderBlobs)
{
    EXPECT_EQ(2, pgVersion(&pidProfiles_Registry));
    // Four 260-byte "old" elements filled with a pattern that would be poison if it were loaded.
    static uint8_t oldBlob[260 * PID_PROFILE_COUNT];
    memset(oldBlob, 0xA5, sizeof(oldBlob));
    EXPECT_FALSE(pgLoad(&pidProfiles_Registry, oldBlob, sizeof(oldBlob), 13));
    EXPECT_FALSE(pgLoad(&pidProfiles_Registry, oldBlob, sizeof(oldBlob), 14)); // b11 tester build (with adrc_zeta_*)
    EXPECT_FALSE(pgLoad(&pidProfiles_Registry, oldBlob, sizeof(oldBlob), 15)); // PR head / mp1 / mp2, before upstream #15546
    for (int i = 0; i < PID_PROFILE_COUNT; i++) {
        EXPECT_EQ(10, pidProfilesMutable(i)->adrc_ground_wc);
        EXPECT_EQ(100, pidProfilesMutable(i)->adrc_b0_scale_min);
    }
    // Same version, same size: loads.
    static pidProfile_t cur[PID_PROFILE_COUNT];
    for (int i = 0; i < PID_PROFILE_COUNT; i++) { resetPidProfile(&cur[i]); cur[i].adrc_ground_wc = 20 + i; }
    EXPECT_FALSE(pgLoad(&pidProfiles_Registry, cur, sizeof(cur), 1)); // previous layout, even at equal size
    EXPECT_TRUE(pgLoad(&pidProfiles_Registry, cur, sizeof(cur), 2));
    for (int i = 0; i < PID_PROFILE_COUNT; i++) {
        EXPECT_EQ(20 + i, pidProfilesMutable(i)->adrc_ground_wc);
    }
}

// b11 defaults (D1-D3 of the PR discussion): ground wc on, SQRT law, b0 floor off, the two opt-ins off.
TEST(pidProfileLayoutTest, B11DefaultsAreTheVotedOnes)
{
    pidProfile_t p;
    resetPidProfile(&p);
    EXPECT_EQ(10, p.adrc_ground_wc);
    EXPECT_EQ(100, p.adrc_wc_ramp_ms);
    EXPECT_EQ(40, p.adrc_ground_dgain);
    EXPECT_EQ(100, p.adrc_b0_scale_min);
    EXPECT_EQ(0, p.adrc_sat_z3_inhibit);
    EXPECT_EQ(ADRC_B0_LAW_SQRT, p.adrc.b0Law);
    EXPECT_EQ(35, p.adrc.hoverThrottlePercent);
}

TEST(pidProfileLayoutTest, AdrcGroundWcFieldsAreAppendedAtTheEnd)
{
    EXPECT_GT(offsetof(pidProfile_t, adrc_ground_wc), offsetof(pidProfile_t, chirp_time_seconds));
    EXPECT_GT(offsetof(pidProfile_t, adrc_wc_ramp_ms), offsetof(pidProfile_t, adrc_ground_wc));
    EXPECT_GT(offsetof(pidProfile_t, adrc_ground_dgain), offsetof(pidProfile_t, adrc_wc_ramp_ms));
    EXPECT_GT(offsetof(pidProfile_t, adrc_b0_scale_min), offsetof(pidProfile_t, adrc_ground_dgain));
    EXPECT_GT(offsetof(pidProfile_t, adrc_sat_z3_inhibit), offsetof(pidProfile_t, adrc_b0_scale_min));
    EXPECT_LE(sizeof(pidProfile_t) - offsetof(pidProfile_t, adrc_ground_wc), 12u);
}

static int runImpact(float jerkMagnitude)
{
    disarmCount = 0;
    simulatedThrottleRaised = true;
    acc.jerkMagnitude = jerkMagnitude;
    pidController(pidProfile, currentTestTime());
    acc.jerkMagnitude = 0.0f;
    return disarmCount;
}

TEST(pidControllerTest, testAutoLandingImpactDisarm)
{
    resetTest();
    pidProfile->landing_disarm_threshold = 0;
    pidInit(pidProfile);
    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);

    // EZ disarm stays opt-in for manual flight
    simulatedMaxRcDeflectionAbs = 0.0f;
    simulatedMixerGetRcThrottle = 0.0f;
    simulatedBelowLandingAltitude = true;
    EXPECT_EQ(0, runImpact(2000.0f));

    // nor in an autopilot mode that is not landing, such as a rescue climbing out
    ENABLE_FLIGHT_MODE(GPS_RESCUE_MODE);
    EXPECT_EQ(0, runImpact(2000.0f));

    // touching down in an autopilot landing disarms by default
    simulatedAutopilotLanding = true;
    EXPECT_EQ(1, runImpact(2000.0f));

    // but not on acc noise, nor above the landing altitude
    EXPECT_EQ(0, runImpact(150.0f));
    simulatedBelowLandingAltitude = false;
    EXPECT_EQ(0, runImpact(2000.0f));
    simulatedBelowLandingAltitude = true;

    // nor under a nav mode outside alt hold and rescue, with the throttle stick left up
    DISABLE_FLIGHT_MODE(GPS_RESCUE_MODE);
    simulatedMixerGetRcThrottle = 0.5f;
    simulatedMaxRcDeflectionAbs = 0.3f;
    EXPECT_EQ(1, runImpact(2000.0f));
    simulatedAutopilotLanding = false;
    EXPECT_EQ(0, runImpact(2000.0f));
    simulatedAutopilotLanding = true;
    simulatedMixerGetRcThrottle = 0.0f;
    simulatedMaxRcDeflectionAbs = 0.0f;
    ENABLE_FLIGHT_MODE(GPS_RESCUE_MODE);

    // not for a wing
    simulatedFixedWing = true;
    EXPECT_EQ(0, runImpact(2000.0f));
    simulatedFixedWing = false;

    // a user threshold still takes precedence
    pidProfile->landing_disarm_threshold = 250;
    pidInit(pidProfile);
    EXPECT_EQ(0, runImpact(1000.0f));
    EXPECT_EQ(1, runImpact(2000.0f));

    // and gets the landing sensitivity only while landing, not in a rescue flying home below the takeoff point
    simulatedAutopilotLanding = false;
    EXPECT_EQ(0, runImpact(2000.0f));
    EXPECT_EQ(1, runImpact(3000.0f));
}

#ifdef USE_WING
// Fly the TPA speed model at full throttle, nose straight down, until it settles and return the settled speed
static float runWingTpaDive(void)
{
    simulatedFixedWing = true;
    simulatedMotorOutputRms = 1.0f;
    attitude.values.pitch = 900; // nose down, 0.1 degrees
    gyro.targetLooptime = 125; // 8 kHz
    pidInit(pidProfile);
    pidResetTpaSpeed();
    const int loops = (int)(30.0f * pidRuntime.pidFrequency); // far longer than the model's time constant
    for (int loop = 0; loop < loops; loop++) {
        pidUpdateTpaFactor(1.0f);
    }
    return pidGetWingTpaSpeed();
}

TEST(pidControllerTest, testTpaSpeedBasicMaxSpeedIsDiveSpeed)
{
    resetTest();
    pidProfile->tpa_speed_type = TPA_SPEED_BASIC;
    const float diveSpeed = runWingTpaDive();
    // The speed the estimate settles at is the speed TPA is normalised by, so it must not pass it
    EXPECT_NEAR(diveSpeed, pidRuntime.tpaSpeed.maxSpeed, 0.01f * pidRuntime.tpaSpeed.maxSpeed);
}

TEST(pidControllerTest, testTpaSpeedAdvancedMaxSpeedIsDiveSpeed)
{
    resetTest();
    pidProfile->tpa_speed_type = TPA_SPEED_ADVANCED;
    const float diveSpeed = runWingTpaDive();
    EXPECT_NEAR(diveSpeed, pidRuntime.tpaSpeed.maxSpeed, 0.01f * pidRuntime.tpaSpeed.maxSpeed);
}
#endif
