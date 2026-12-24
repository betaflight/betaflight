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

#include "unittest_macros.h"
#include "gtest/gtest.h"
#include "platform.h"

#if defined(UNIT_TEST_WITHOUT_GPS) && (defined(USE_GPS) || !defined(USE_PITOT))
#error "The pitot-only PSAS tests require USE_PITOT and no USE_GPS."
#endif

extern "C" {
    #include "common/axis.h"
    #include "common/maths.h"
    #include "flight/pid.h"
    #include "flight/psas.h"
    #include "flight/psas_trimming.h"
    #include "flight/servos.h"
    #include "build/debug.h"
    #include "sensors/gyro.h"
    #include "sensors/acceleration.h"
    #include "sensors/pitot.h"
#ifdef USE_GPS
    #include "io/gps.h"
#endif // USE_GPS
    #include "fc/rc_modes.h"
    #include "fc/runtime_config.h"

    float updateAccelZHoldingController(float pitchStick, float accelZ);

    pidRuntime_t pidRuntime;
    extern psasRuntime_t psasRuntime;
    extern psas_trimming_data_t psasTrimmingData;
    extern uint8_t psasTrimmingRequestedState;
    struct psasProfile_s *currentPsasProfile;
    struct pidProfile_s *currentPidProfile;
    pidAxisData_t pidData[XYZ_AXIS_COUNT];
    int16_t debug[DEBUG16_VALUE_COUNT];
    uint8_t debugMode;
    acc_t acc;
    gyro_t gyro;
    pitot_t pitot;
#ifdef USE_GPS
    gpsSolutionData_t gpsSol;
    uint8_t stateFlags = 0;
    static bool pitotConfigured;
#endif // USE_GPS
    uint16_t flightModeFlags = 0;
    uint8_t armingFlags = 0;
    float testRcDeflection[3] = { 0.0f, 0.0f, 0.0f };
    float testStickWithCurves[3] = { 0.0f, 0.0f, 0.0f };

    static bool fixedWing;
    static bool gyroOverflow;
    static bool aoaLimiterSwitch;
    static bool pitotCalibrated;
    static uint8_t currentPsasProfileIndex;
    static uint32_t sensorMask;
    static float tpaFactors[XYZ_AXIS_COUNT];

    bool isFixedWing(void)
    {
        return fixedWing;
    }

    float getStickDeflectionWithCurves(int axis)
    {
        return testStickWithCurves[axis];
    }

    float getRcDeflection(int axis) { return testRcDeflection[axis]; }
    float getTpaFactor(const pidProfile_t *pidProfile, int axis, term_e term)
    {
        UNUSED(pidProfile);
        return term == TERM_D ? tpaFactors[axis] : 1.0f;
    }
    bool IS_RC_MODE_ACTIVE(boxId_e boxId)
    {
        return boxId == BOXAOALIMITER && aoaLimiterSwitch;
    }
    bool sensors(uint32_t mask) { return (sensorMask & mask) != 0; }
    bool gyroOverflowDetected(void) { return gyroOverflow; }
#ifdef USE_GPS
    bool pitotIsConfigured(void) { return pitotConfigured; }
#endif // USE_GPS
    bool pitotIsCalibrated(void) { return pitotCalibrated; }
    uint8_t getCurrentPsasProfileIndex(void) { return currentPsasProfileIndex; }

    #include "common/time.h"

    static timeUs_t mockMicros = 0;
    timeUs_t micros(void)
    {
        return mockMicros;
    }
}

class PsasTest : public ::testing::Test {
protected:
    psasProfile_t profile;

    void SetUp() override
    {
        fixedWing = true;
        gyroOverflow = false;
        aoaLimiterSwitch = false;
#ifdef USE_GPS
        pitotConfigured = false;
        stateFlags = 0;
        gpsSol = {};
#endif // USE_GPS
        pitotCalibrated = false;
        currentPsasProfileIndex = 0;
        sensorMask = SENSOR_ACC;
        flightModeFlags = 0;

        memset(&psasData, 0, sizeof(psasData));
        memset(&psasRuntime, 0, sizeof(psasRuntime));
        memset(&psasTrimmingData, 0, sizeof(psasTrimmingData));
        psasTrimmingRequestedState = TRIMMING_OFF;
        memset(pidData, 0, sizeof(pidData));
        memset(testRcDeflection, 0, sizeof(testRcDeflection));
        memset(testStickWithCurves, 0, sizeof(testStickWithCurves));
        pidRuntime = {};
        pidRuntime.dT = 0.001f;
        acc = {};
        acc.dev.acc_1G_rec = 1.0f;
        acc.accADC.z = 1.0f;
        gyro = {};
        pitot = {};
        for (float &factor : tpaFactors) {
            factor = 1.0f;
        }

        resetPsasProfile(&profile);
        profile.psas_trim_entry_mode = PSAS_TRIM_ENTRY_FIRST;
        currentPsasProfile = &profile;
        mockMicros = 0;
    }

    void TearDown() override
    {
        flightModeFlags = 0;
        psasHandleMode();
        currentPsasProfile = nullptr;
    }

    void startPsas()
    {
        psasInit(currentPsasProfile);
        flightModeFlags = PSAS_MODE;
    }

#ifdef USE_GPS
    void setGpsSpeed(uint16_t speedCms)
    {
        stateFlags |= GPS_FIX;
        gpsSol.numSat = GPS_MIN_SAT_COUNT + 1;
        gpsSol.speed3d = speedCms;
    }
#endif // USE_GPS

    void configureLiftEstimation()
    {
        profile.psas_wing_load = 1000;
        profile.psas_air_density = 1000;
#ifdef USE_GPS
        setGpsSpeed(2000);
#else
        sensorMask |= SENSOR_PITOT;
        pitotCalibrated = true;
        pitot.diffPressure = 200.0f;
#endif // USE_GPS
    }

    void runPsasForTicks(int ticks)
    {
        for (int i = 0; i < ticks; i++) {
            psasHandleMode();
        }
    }
};

// Mirrors the conversion in psasHandleMode(): pidData.Sum is in PID units,
// psasData.*.Sum is in PSAS percent (±100). Both reach servoMixer() in ±500,
// so matching them gives psasPercent = pidSum * 0.7 / 5.
static float pidSumToPsasPercent(float pidSum)
{
    return pidSum * PID_SERVO_MIXER_SCALING
                  * PSAS_OUTPUT_RANGE / SERVO_MIXER_INPUT_RANGE;
}

// After fixed-wing activation, switching off reports PSAS_FINISHED once before PSAS_OFF.
TEST_F(PsasTest, ModeRequiresFixedWingAndPsasSwitch)
{
    EXPECT_EQ(psasHandleMode(), PSAS_OFF);

    startPsas();
    fixedWing = false;
    EXPECT_EQ(psasHandleMode(), PSAS_OFF);

    fixedWing = true;
    EXPECT_EQ(psasHandleMode(), PSAS_WORK);

    flightModeFlags = 0;
    EXPECT_EQ(psasHandleMode(), PSAS_FINISHED);
    EXPECT_EQ(psasHandleMode(), PSAS_OFF);
}

// The first update clears all PID terms. A later update preserves a newly written term.
TEST_F(PsasTest, ModeClearsPidTermsOnlyOnEntry)
{
    for (pidAxisData_t &axis : pidData) {
        axis = { 1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 15.0f };
    }

    startPsas();
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    for (const pidAxisData_t &axis : pidData) {
        EXPECT_FLOAT_EQ(axis.P, 0.0f);
        EXPECT_FLOAT_EQ(axis.I, 0.0f);
        EXPECT_FLOAT_EQ(axis.D, 0.0f);
        EXPECT_FLOAT_EQ(axis.F, 0.0f);
        EXPECT_FLOAT_EQ(axis.S, 0.0f);
        EXPECT_FLOAT_EQ(axis.Sum, 0.0f);
    }

    pidData[FD_ROLL].I = 3.0f;
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_FLOAT_EQ(pidData[FD_ROLL].I, 3.0f);
}

// After re-entry, the first sample produces the same damping and stability as a fresh start.
TEST_F(PsasTest, ModeExitClearsOutputsAndResetsAxisFilters)
{
    testStickWithCurves[FD_ROLL] = 0.25f;
    gyro.gyroADCf[FD_PITCH] = 200.0f;
    gyro.gyroADCf[FD_YAW] = -100.0f;
    profile.psas_pitch_accel_i_gain = 100;
    profile.psas_pitch_stability_gain = 100;
    acc.accADC.z = 2.0f;
    acc.accADC.y = 0.5f;

    startPsas();
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    const psas_data_t first = psasData;
    ASSERT_LT(first.pitch.damping, 0.0f);
    ASSERT_GT(first.yaw.damping, 0.0f);
    ASSERT_GT(first.pitch.stability, 0.0f);
    ASSERT_LT(first.yaw.stability, 0.0f);
    ASSERT_GT(psasData.pitch.I, 0.0f);

    runPsasForTicks(100);
    ASSERT_GT(psasData.pitch.damping, first.pitch.damping);
    ASSERT_LT(psasData.yaw.damping, first.yaw.damping);
    ASSERT_GT(psasData.pitch.stability, first.pitch.stability);
    ASSERT_LT(psasData.yaw.stability, first.yaw.stability);

    flightModeFlags = 0;
    ASSERT_EQ(psasHandleMode(), PSAS_FINISHED);
    EXPECT_FLOAT_EQ(psasData.roll.Sum, 0.0f);
    EXPECT_FLOAT_EQ(psasData.pitch.Sum, 0.0f);
    EXPECT_FLOAT_EQ(psasData.yaw.Sum, 0.0f);
    EXPECT_FLOAT_EQ(psasData.pitch.I, 0.0f);

    flightModeFlags = PSAS_MODE;
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_FLOAT_EQ(psasData.pitch.damping, first.pitch.damping);
    EXPECT_FLOAT_EQ(psasData.yaw.damping, first.yaw.damping);
    EXPECT_FLOAT_EQ(psasData.pitch.stability, first.pitch.stability);
    EXPECT_FLOAT_EQ(psasData.yaw.stability, first.yaw.stability);
}

// Check the signed contributions of roll damping and unfiltered pitch and yaw stability.
TEST_F(PsasTest, CombinesPilotInputWithDampingAndStability)
{
    profile.psas_stick_gain[FD_ROLL] = 80;
    profile.psas_pitch_stability_gain = 100;
    profile.psas_yaw_stability_gain = 120;
    profile.psas_accel_z_filter_freq = 0;
    profile.psas_accel_y_filter_freq = 0;
    testStickWithCurves[FD_ROLL] = 0.5f;
    testStickWithCurves[FD_PITCH] = -0.25f;
    testStickWithCurves[FD_YAW] = 0.25f;
    gyro.gyroADCf[FD_ROLL] = 500.0f;
    acc.accADC.z = 2.0f;
    acc.accADC.y = 0.5f;

    startPsas();
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_FLOAT_EQ(psasData.roll.Sum, 30.0f);
    EXPECT_FLOAT_EQ(psasData.pitch.Sum, -15.0f);
    EXPECT_FLOAT_EQ(psasData.yaw.Sum, 19.0f);
}

// With gyro overflow and no accelerometer, each axis follows only the pilot input.
TEST_F(PsasTest, IgnoresOverflowedGyroAndMissingAccelerometer)
{
    profile.psas_pitch_stability_gain = 100;
    profile.psas_pitch_accel_p_gain = 500;
    profile.psas_pitch_accel_i_gain = 100;
    gyroOverflow = true;
    sensorMask = 0;
    gyro.gyroADCf[FD_ROLL] = 500.0f;
    gyro.gyroADCf[FD_PITCH] = 200.0f;
    gyro.gyroADCf[FD_YAW] = -100.0f;
    acc.accADC.z = 2.0f;
    acc.accADC.y = 0.5f;
    testStickWithCurves[FD_ROLL] = 0.25f;
    testStickWithCurves[FD_PITCH] = -0.25f;
    testStickWithCurves[FD_YAW] = 0.5f;

    startPsas();
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_FLOAT_EQ(psasData.roll.Sum, 25.0f);
    EXPECT_FLOAT_EQ(psasData.pitch.Sum, -25.0f);
    EXPECT_FLOAT_EQ(psasData.yaw.Sum, 50.0f);
    EXPECT_FLOAT_EQ(psasData.pitch.I, 0.0f);
}

// Full stick deflection at 150% gain saturates each axis at -100% or +100%.
TEST_F(PsasTest, LimitsControlOutputsOnAllAxes)
{
    for (uint8_t &gain : profile.psas_stick_gain) {
        gain = 150;
    }

    startPsas();
    const float directions[] = { 1.0f, -1.0f };
    for (float direction : directions) {
        SCOPED_TRACE(direction);
        for (float &stick : testStickWithCurves) {
            stick = direction;
        }
        ASSERT_EQ(psasHandleMode(), PSAS_WORK);
        EXPECT_FLOAT_EQ(psasData.roll.Sum, 100.0f * direction);
        EXPECT_FLOAT_EQ(psasData.pitch.Sum, 100.0f * direction);
        EXPECT_FLOAT_EQ(psasData.yaw.Sum, 100.0f * direction);
    }
}

// A proportional gain alone produces no pitch correction for a 1 g error.
TEST_F(PsasTest, AccelHoldRequiresIntegralGain)
{
    profile.psas_pitch_accel_p_gain = 500;
    acc.accADC.z = 2.0f;

    startPsas();
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_FLOAT_EQ(psasData.pitch.Sum, 0.0f);
    EXPECT_FLOAT_EQ(psasData.pitch.accelP, 0.0f);
    EXPECT_FLOAT_EQ(psasData.pitch.I, 0.0f);
}

// A 98% pilot command leaves 2% for the pitch integrator in either direction.
TEST_F(PsasTest, AccelHoldLimitsIntegratorToAvailablePitchOutput)
{
    profile.psas_stick_gain[FD_PITCH] = 98;
    profile.psas_pitch_accel_max = 30;
    profile.psas_pitch_accel_min = 10;
    profile.psas_pitch_accel_i_gain = 200;

    const float directions[] = { 1.0f, -1.0f };
    for (float direction : directions) {
        SCOPED_TRACE(direction);
        testStickWithCurves[FD_PITCH] = direction;
        startPsas();
        ASSERT_EQ(psasHandleMode(), PSAS_WORK);
        EXPECT_FLOAT_EQ(psasData.pitch.I, 0.4f * direction);

        runPsasForTicks(7);
        EXPECT_FLOAT_EQ(psasData.pitch.I, 2.0f * direction);
        EXPECT_FLOAT_EQ(psasData.pitch.Sum, 100.0f * direction);

        testStickWithCurves[FD_PITCH] = 0.0f;
        ASSERT_EQ(psasHandleMode(), PSAS_WORK);
        EXPECT_FLOAT_EQ(psasData.pitch.Sum, 2.0f * direction);

        flightModeFlags = 0;
        ASSERT_EQ(psasHandleMode(), PSAS_FINISHED);
    }
}

// The mask selects stick and feedback gains independently. PSAS adds yaw trim after scaling.
TEST_F(PsasTest, TpaGainsApplyOnlyToSelectedTermsAndAxes)
{
    profile.psas_speed_curve_enabled_mask = (1 << FD_ROLL) | (1 << FD_YAW)
        | (1 << (FD_PITCH + XYZ_AXIS_COUNT)) | (1 << (FD_YAW + XYZ_AXIS_COUNT));
    tpaFactors[FD_ROLL] = 0.5f;
    tpaFactors[FD_PITCH] = 1.5f;
    tpaFactors[FD_YAW] = 0.75f;
    for (float &stick : testStickWithCurves) {
        stick = 0.4f;
    }
    gyro.gyroADCf[FD_ROLL] = 500.0f;
    profile.psas_trim_enabled_mask = 1 << FD_YAW;
    profile.psas_trim_neutral[FD_YAW] = 10.0f;

    startPsas();
    setPsasTrimmingState(TRIMMING_FIX);
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_FLOAT_EQ(psasRuntime.speed_gains.main[FD_PITCH], 1.0f);
    EXPECT_FLOAT_EQ(psasRuntime.speed_gains.main[FD_YAW], 0.75f);
    EXPECT_FLOAT_EQ(psasData.roll.Sum, 35.0f);
    EXPECT_FLOAT_EQ(psasData.pitch.Sum, 60.0f);
    EXPECT_FLOAT_EQ(psasData.yaw.Sum, 40.0f);
}

#ifdef USE_GPS
// Three GPS speeds exercise the linear roll stick curve, the quadratic curve, and both gain limits.
TEST_F(PsasTest, GpsSpeedUsesSeparateRollStickCurveAndClampsGains)
{
    profile.psas_speed_curve_mode = SPEED_CURVE_MODE_SPEED_GPS;
    profile.psas_speed_curve_enabled_mask = (1 << FD_ROLL) | (1 << (FD_ROLL + XYZ_AXIS_COUNT))
        | (1 << (FD_PITCH + XYZ_AXIS_COUNT));
    profile.psas_speed_main_curve_min = 30;
    profile.psas_speed_stick_curve_max = 150;

    setGpsSpeed(2500);
    startPsas();
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_FLOAT_EQ(psasRuntime.speed_gains.main[FD_ROLL], 0.64f);
    EXPECT_FLOAT_EQ(psasRuntime.speed_gains.stick[FD_ROLL], 0.8f);
    EXPECT_FLOAT_EQ(psasRuntime.speed_gains.stick[FD_PITCH], 0.64f);
    EXPECT_FLOAT_EQ(psasRuntime.speed_gains.stick[FD_YAW], 1.0f);

    gpsSol.speed3d = 1000;
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_FLOAT_EQ(psasRuntime.speed_gains.main[FD_ROLL], 2.0f);
    EXPECT_FLOAT_EQ(psasRuntime.speed_gains.stick[FD_ROLL], 1.5f);
    EXPECT_FLOAT_EQ(psasRuntime.speed_gains.stick[FD_PITCH], 1.5f);

    gpsSol.speed3d = 4000;
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_FLOAT_EQ(psasRuntime.speed_gains.main[FD_ROLL], 0.3f);
    EXPECT_FLOAT_EQ(psasRuntime.speed_gains.stick[FD_PITCH], 0.5f);
}

// A lost GPS fix or a satellite count at the minimum threshold restores unity gain.
TEST_F(PsasTest, GpsSpeedFallsBackToReferenceWithoutFixOrEnoughSatellites)
{
    profile.psas_speed_curve_mode = SPEED_CURVE_MODE_SPEED_GPS;
    profile.psas_speed_curve_enabled_mask = 1 << FD_ROLL;
    setGpsSpeed(4000);
    startPsas();
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_FLOAT_EQ(psasRuntime.speed_gains.main[FD_ROLL], 0.25f);

    stateFlags = 0;
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_FLOAT_EQ(psasRuntime.speed_gains.main[FD_ROLL], 1.0f);

    stateFlags = GPS_FIX;
    gpsSol.numSat = GPS_MIN_SAT_COUNT;
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_FLOAT_EQ(psasRuntime.speed_gains.main[FD_ROLL], 1.0f);
}
#endif // USE_GPS

// An estimated airspeed twice the reference speed gives a gain of 0.25.
TEST_F(PsasTest, EstimatedAirspeedUsesTpaSpeed)
{
    profile.psas_speed_curve_mode = SPEED_CURVE_MODE_AIRSPEED_TPA;
    profile.psas_speed_curve_enabled_mask = 1 << FD_PITCH;
    pidRuntime.tpaSpeed.speed = 40.0f;
#ifdef USE_GPS
    setGpsSpeed(2000);
#endif // USE_GPS

    startPsas();
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_FLOAT_EQ(psasRuntime.speed_gains.main[FD_PITCH], 0.25f);
}

// The gain returns to unity if the pitot sensor is missing or uncalibrated.
TEST_F(PsasTest, PitotSpeedRequiresSensorAndCalibration)
{
    profile.psas_speed_curve_mode = SPEED_CURVE_MODE_AIRSPEED_PITOT;
    profile.psas_speed_curve_enabled_mask = 1 << FD_YAW;
    pitotCalibrated = true;
    pitot.airspeed = 4000.0f;
    startPsas();

    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_FLOAT_EQ(psasRuntime.speed_gains.main[FD_YAW], 1.0f);

    sensorMask |= SENSOR_PITOT;
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_FLOAT_EQ(psasRuntime.speed_gains.main[FD_YAW], 0.25f);

    pitotCalibrated = false;
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_FLOAT_EQ(psasRuntime.speed_gains.main[FD_YAW], 1.0f);
}

#ifdef USE_GPS
// Losing the GPS fix restarts the three-second lift validation period.
TEST_F(PsasTest, LiftReadinessRequiresContinuousValidAirspeed)
{
    configureLiftEstimation();
    profile.psas_aoa_limiter_gain = 100;
    aoaLimiterSwitch = true;
    startPsas();

    runPsasForTicks(2000);
    EXPECT_EQ(psasData.pitch.aoaLimiterState, LIMITER_NOT_READY);

    stateFlags = 0;
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    setGpsSpeed(2000);
    runPsasForTicks(2000);
    EXPECT_EQ(psasData.pitch.aoaLimiterState, LIMITER_NOT_READY);

    runPsasForTicks(1100);
    EXPECT_EQ(psasData.pitch.aoaLimiterState, LIMITER_ON);
    EXPECT_FLOAT_EQ(psasData.pitch.I, 0.0f);
}
#endif // USE_GPS

// Leaving PSAS resets lift validation even when the speed source stays valid.
TEST_F(PsasTest, LiftReadinessRestartsAfterPsasExit)
{
    configureLiftEstimation();
    profile.psas_aoa_limiter_gain = 100;
    aoaLimiterSwitch = true;
    startPsas();
    runPsasForTicks(3100);
    ASSERT_EQ(psasData.pitch.aoaLimiterState, LIMITER_ON);

    flightModeFlags = 0;
    ASSERT_EQ(psasHandleMode(), PSAS_FINISHED);

    flightModeFlags = PSAS_MODE;
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_EQ(psasData.pitch.aoaLimiterState, LIMITER_NOT_READY);
    runPsasForTicks(1999);
    EXPECT_EQ(psasData.pitch.aoaLimiterState, LIMITER_NOT_READY);

    runPsasForTicks(1100);
    EXPECT_EQ(psasData.pitch.aoaLimiterState, LIMITER_ON);
}

// Lift requires calibrated pitot pressure above the threshold when a pitot is configured.
TEST_F(PsasTest, LiftEstimationRejectsUncalibratedPitotAndLowPressure)
{
    configureLiftEstimation();
    profile.psas_aoa_limiter_gain = 100;
    aoaLimiterSwitch = true;
    sensorMask |= SENSOR_PITOT;
#ifdef USE_GPS
    pitotConfigured = true;
#endif // USE_GPS
    pitotCalibrated = false;
    pitot.diffPressure = 200.0f;
    startPsas();

    runPsasForTicks(3100);
    EXPECT_EQ(psasData.pitch.aoaLimiterState, LIMITER_NOT_READY);

    pitotCalibrated = true;
    runPsasForTicks(3100);
    EXPECT_EQ(psasData.pitch.aoaLimiterState, LIMITER_ON);

    pitot.diffPressure = 1.0f;
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_EQ(psasData.pitch.aoaLimiterState, LIMITER_NOT_READY);
}

// A forecast crossing of either lift limit suppresses acceleration hold.
TEST_F(PsasTest, LiftForecastTakesPriorityOverAccelHoldInBothDirections)
{
    configureLiftEstimation();
    profile.psas_aoa_limiter_gain = 200;
    profile.psas_servo_time = 100;
    profile.psas_stick_gain[FD_PITCH] = 5;
    profile.psas_pitch_accel_min = 10;
    profile.psas_pitch_accel_p_gain = 500;
    profile.psas_pitch_accel_i_gain = 100;

    const float directions[] = { 1.0f, -1.0f };
    for (float direction : directions) {
        SCOPED_TRACE(direction);
        aoaLimiterSwitch = true;
        testStickWithCurves[FD_PITCH] = direction > 0.0f ? 0.0f : 1.0f;
        acc.accADC.z = direction;
        startPsas();
        runPsasForTicks(3100);
        ASSERT_EQ(psasData.pitch.aoaLimiterState, LIMITER_ON);
        ASSERT_FLOAT_EQ(psasData.pitch.I, 0.0f);

        // At 2 g the lift coefficient magnitude stays below 1.0. The forecast crosses the limit.
        acc.accADC.z = 2.0f * direction;
        ASSERT_EQ(psasHandleMode(), PSAS_WORK);
        EXPECT_EQ(psasData.pitch.aoaLimiterState, LIMITER_ACTIVE);
        EXPECT_FLOAT_EQ(psasData.pitch.accelP, 0.0f);
        EXPECT_FLOAT_EQ(psasData.pitch.I, direction);

        aoaLimiterSwitch = false;
        ASSERT_EQ(psasHandleMode(), PSAS_WORK);
        EXPECT_EQ(psasData.pitch.aoaLimiterState, LIMITER_DISABLED);
        EXPECT_FLOAT_EQ(psasData.pitch.accelP, 50.0f * direction);
        EXPECT_FLOAT_EQ(psasData.pitch.I, 1.1f * direction);

        flightModeFlags = 0;
        ASSERT_EQ(psasHandleMode(), PSAS_FINISHED);
    }
}

// With acceleration hold disabled, the pitch correction decays toward zero after switch-off.
TEST_F(PsasTest, LimiterCorrectionDecaysWhenSwitchTurnsOff)
{
    configureLiftEstimation();
    profile.psas_aoa_limiter_gain = 200;
    profile.psas_servo_time = 100;
    aoaLimiterSwitch = true;
    startPsas();
    runPsasForTicks(3100);
    ASSERT_EQ(psasData.pitch.aoaLimiterState, LIMITER_ON);

    acc.accADC.z = 2.0f;
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    ASSERT_EQ(psasData.pitch.aoaLimiterState, LIMITER_ACTIVE);
    ASSERT_FLOAT_EQ(psasData.pitch.I, 1.0f);

    aoaLimiterSwitch = false;
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_EQ(psasData.pitch.aoaLimiterState, LIMITER_DISABLED);
    EXPECT_FLOAT_EQ(psasData.pitch.I, 0.999f);
    EXPECT_FLOAT_EQ(psasData.pitch.Sum, 0.999f);
}

// Yaw assist grows between the lift thresholds and drops to zero when lift becomes invalid.
TEST_F(PsasTest, RollToYawCrossLinkRampsAndClampsWithLift)
{
    configureLiftEstimation();
    profile.psas_roll_yaw_clift_start = 6;
    profile.psas_roll_yaw_clift_stop = 9;
    profile.psas_roll_to_yaw_link = 200;
    testStickWithCurves[FD_ROLL] = 0.5f;
    startPsas();

    runPsasForTicks(3100);
    EXPECT_FLOAT_EQ(psasData.yaw.Sum, 0.0f);

    acc.accADC.z = 1.5f;
    runPsasForTicks(1000);
    EXPECT_NEAR(psasData.yaw.Sum, -4.52f, 0.01f);

    acc.accADC.z = 2.0f;
    runPsasForTicks(1000);
    EXPECT_FLOAT_EQ(psasData.yaw.Sum, -10.0f);

    testStickWithCurves[FD_ROLL] = -0.5f;
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_FLOAT_EQ(psasData.yaw.Sum, 10.0f);

#ifdef USE_GPS
    stateFlags = 0;
#else
    pitot.diffPressure = 0.0f;
#endif // USE_GPS
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_FLOAT_EQ(psasData.yaw.Sum, 0.0f);
}

// A copied roll gain takes effect immediately when the destination is the active profile.
TEST_F(PsasTest, CopyProfileOnlyReinitializesActiveDestination)
{
    currentPsasProfileIndex = 2;
    currentPsasProfile = psasProfilesMutable(currentPsasProfileIndex);
    resetPsasProfile(currentPsasProfile);
    psasProfile_t *source = psasProfilesMutable(1);
    resetPsasProfile(source);
    source->psas_stick_gain[FD_ROLL] = 80;
    testStickWithCurves[FD_ROLL] = 0.5f;
    startPsas();

    psasCopyProfile(0, 1);
    EXPECT_EQ(psasProfiles(0)->psas_stick_gain[FD_ROLL], 80);
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_FLOAT_EQ(psasData.roll.Sum, 50.0f);

    psasCopyProfile(currentPsasProfileIndex, 1);
    EXPECT_EQ(currentPsasProfile->psas_stick_gain[FD_ROLL], 80);
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_FLOAT_EQ(psasData.roll.Sum, 40.0f);
}

// Out-of-range indices and self-copy leave the active profile and pitch integrator intact.
TEST_F(PsasTest, CopyProfileIgnoresInvalidIndicesAndSelfCopy)
{
    currentPsasProfile = psasProfilesMutable(0);
    resetPsasProfile(currentPsasProfile);
    psasInit(currentPsasProfile);
    psasData.pitch.I = 5.0f;

    psasCopyProfile(0, PSAS_PROFILE_COUNT);
    psasCopyProfile(PSAS_PROFILE_COUNT, 0);
    psasCopyProfile(0, 0);

    EXPECT_EQ(currentPsasProfile->psas_stick_gain[FD_ROLL], 100);
    EXPECT_FLOAT_EQ(psasData.pitch.I, 5.0f);
}

static void resetPsasState(void)
{
    memset(&psasData,    0, sizeof(psasData));
    memset(&psasRuntime, 0, sizeof(psasRuntime));

    psasRuntime.pitch_accel_max    = 2.0f;   // +2G
    psasRuntime.pitch_accel_min    = -1.0f;  // -1G
    psasRuntime.pitch_accel_p_gain = 50.0f;
    psasRuntime.pitch_accel_i_gain = 100.0f;
    psasRuntime.servoVelocityLimit = 100.0f;
    psasRuntime.speed_gains.stick[FD_PITCH] = 1.0f;

    pidRuntime.dT = 0.001f; // 1 kHz
}

TEST(PsasAccelZHold, ZeroErrorProducesZeroOutput)
{
    resetPsasState();
    // stick=0 → req=1.0; accelZ=1.0 → delta=0
    const float out = updateAccelZHoldingController(0.0f, 1.0f);
    EXPECT_FLOAT_EQ(out, 0.0f);
    EXPECT_FLOAT_EQ(psasData.pitch.I, 0.0f);
}

TEST(PsasAccelZHold, PositiveErrorProducesPositiveOutput)
{
    resetPsasState();
    // delta=+1.0; P=1.0*50=50; I+=100*0.001=0.1
    const float out = updateAccelZHoldingController(0.0f, 2.0f);
    EXPECT_FLOAT_EQ(out, 50.0f);
    EXPECT_FLOAT_EQ(psasData.pitch.I, 0.1f);
}

TEST(PsasAccelZHold, NegativeErrorProducesNegativeOutput)
{
    resetPsasState();
    // delta=-0.5; P=-25; I=-0.05
    const float out = updateAccelZHoldingController(0.0f, 0.5f);
    EXPECT_FLOAT_EQ(out, -25.0f);
    EXPECT_FLOAT_EQ(psasData.pitch.I, -0.05f);
}

TEST(PsasAccelZHold, FullNegativeStickRequestsMaxAccel)
{
    resetPsasState();
    // stick=-1 → req=2.0 (максимум); accelZ=2.0 → delta=0
    const float outMax = updateAccelZHoldingController(-1.0f, 2.0f);
    EXPECT_FLOAT_EQ(outMax, 0.0f);

    // stick=+1 → req=-1.0 (минимум/клэмп); accelZ=-1.0 → delta=0
    const float outMin = updateAccelZHoldingController(1.0f, -1.0f);
    EXPECT_NEAR(outMin, 0.0f, 1e-5f);
}

TEST(PsasAccelZHold, FullPositiveStickRequestsMinAccel)
{
    resetPsasState();
    // stick=+1 → req=-1.0; accelZ=-1.0 → delta=0
    const float out = updateAccelZHoldingController(1.0f, -1.0f);
    EXPECT_FLOAT_EQ(out, 0.0f);
}

TEST(PsasAccelZHold, HalfPositiveStickRequestsZeroG)
{
    resetPsasState();
    // stick=+0.5 → req=0.0; accelZ=0.0 → delta=0
    const float out = updateAccelZHoldingController(0.5f, 0.0f);
    EXPECT_FLOAT_EQ(out, 0.0f);
}

TEST(PsasAccelZHold, ItermAccumulatesOverIterations)
{
    resetPsasState();
    // 10 iterations × 0.1 → I=1.0
    for (int i = 0; i < 10; i++) {
        updateAccelZHoldingController(0.0f, 2.0f);
    }
    EXPECT_NEAR(psasData.pitch.I, 1.0f, 1e-5f);
}

TEST(PsasAccelZHold, PositiveServoVelocityIsClamped)
{
    resetPsasState();
    psasRuntime.pitch_accel_i_gain = 100000.0f;
    // delta=1.0; velocity=100000 → clamp 100; I += 100*0.001 = 0.1
    updateAccelZHoldingController(0.0f, 2.0f);
    EXPECT_NEAR(psasData.pitch.I, 0.1f, 1e-5f);
}

TEST(PsasAccelZHold, NegativeServoVelocityIsClamped)
{
    resetPsasState();
    psasRuntime.pitch_accel_i_gain = 100000.0f;
    // delta=-1.0 → velocity=-100000 → clamp -100; I=-0.1
    updateAccelZHoldingController(0.0f, 0.0f);
    EXPECT_NEAR(psasData.pitch.I, -0.1f, 1e-5f);
}

TEST(PsasAccelZHold, SymmetricResponse)
{
    resetPsasState();
    const float outPos   = updateAccelZHoldingController(0.0f, 2.0f); // delta=+1
    const float itermPos = psasData.pitch.I;

    resetPsasState();
    const float outNeg   = updateAccelZHoldingController(0.0f, 0.0f); // delta=-1
    const float itermNeg = psasData.pitch.I;

    EXPECT_NEAR(outPos,   -outNeg,   1e-5f);
    EXPECT_NEAR(itermPos, -itermNeg, 1e-5f);
}

TEST(PsasAccelZHold, SpeedGainCompressesAccelRange)
{
    resetPsasState();
    psasRuntime.pitch_accel_max = 3.0f;
    psasRuntime.pitch_accel_min = -2.0f;
    psasRuntime.speed_gains.stick[FD_PITCH] = 1.5f;
    // max=MAX(3/1.5,2)=2.0; min=MIN(-2/1.5,-1)=-1.333
    // stick=-1 → req=(1-2)*(-1)+1=2.0; accelZ=2.0 → delta=0
    const float outMax = updateAccelZHoldingController(-1.0f, 2.0f);
    EXPECT_FLOAT_EQ(outMax, 0.0f);

    const float outMin = updateAccelZHoldingController(1.0f, -2.0f / 1.5f);
    EXPECT_NEAR(outMin, 0.0f, 1e-5f);
}

static void setupTrimming(unsigned mask, float cli_deadband, float cli_rate,
                          float cli_limit, float cli_tau_reset)
{
    pidRuntime.dT = 0.001f;   // 1 kHz

    memset(&psasTrimmingData, 0, sizeof(psasTrimmingData));
    mockMicros = 0;

    // k=1 → pt1FilterApply returned input
    for (uint8_t axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        pt1FilterInit(&psasTrimmingData.stickLowpass[axis], 1.0f);
    }

    psasTrimmingData.enabledMask = mask;
    psasTrimmingData.deadband    = cli_deadband * 0.1f;
    psasTrimmingData.rate        = cli_rate     * 0.01f;
    psasTrimmingData.outputRange = cli_limit;
    psasTrimmingData.tauReset    = cli_tau_reset * 0.001f;
    if (mask == 0) {
        psasTrimmingData.state = TRIMMING_OFF;
    }

    memset(testRcDeflection, 0, sizeof(testRcDeflection));
}

TEST(PsasTrimming, InitZeroMaskTurnsOffState)
{
    // Prepare state with nonzero outputs and active TRIMMING_ADJUSTMENT.
    // setupTrimming(0x07,...) leaves enabledMask = 0x07 and does NOT call memset
    // after we set output/state — so the outputs survive until psasTrimmingInit() is called.
    setupTrimming(0x07, 1, 100, 50, 100);

    psasTrimmingData.state = TRIMMING_ADJUSTMENT;
    psasTrimmingData.activeAxis = FD_ROLL;
    psasTrimmingData.output[FD_ROLL]  =  1.0f;
    psasTrimmingData.output[FD_PITCH] = -2.0f;
    psasTrimmingData.output[FD_YAW]   =  3.0f;

    // Profile with fully disabled trimming mask.
    // lowpass_time = 0 → pt1FilterGainFromDelay(0, dT) yields k=1,
    // which is safe for subsequent psasTrimmingUpdate() calls.
    psasProfile_t profile = {};
    profile.psas_trim_enabled_mask = 0;
    profile.psas_trim_lowpass_time = 0;
    profile.psas_trim_deadband    = 0;
    profile.psas_trim_rate        = 0;
    profile.psas_trim_limit       = 0;
    profile.psas_trim_tau_reset   = 0;

    psasTrimmingInit(&profile);

    // Verify that psasTrimmingInit() itself zeroed the outputs
    // and forced the state to TRIMMING_OFF.
    EXPECT_EQ(getPsasTrimmingState(), TRIMMING_OFF);
    EXPECT_FLOAT_EQ(getPsasTrimmingOutput(FD_ROLL),  0.0f);
    EXPECT_FLOAT_EQ(getPsasTrimmingOutput(FD_PITCH), 0.0f);
    EXPECT_FLOAT_EQ(getPsasTrimmingOutput(FD_YAW),   0.0f);
}

TEST(PsasTrimming, InitReplacesPreviousOutputsWithNeutral)
{
    // Enabled axes are reset to their configured neutral position (0 here),
    // not to the outputs left over from a previous session.
    setupTrimming(0x07, 1, 100, 10, 100);
    psasTrimmingData.output[FD_ROLL]  =  5.0f;
    psasTrimmingData.output[FD_PITCH] =  7.0f;
    psasTrimmingData.output[FD_YAW]   = 15.0f;

    psasProfile_t profile = {};
    profile.psas_trim_enabled_mask = 0x05; // ROLL | YAW
    profile.psas_trim_lowpass_time = 0;
    profile.psas_trim_limit        = 10;

    psasTrimmingInit(&profile);

    EXPECT_FLOAT_EQ(getPsasTrimmingOutput(FD_ROLL),   0.0f);
    EXPECT_FLOAT_EQ(getPsasTrimmingOutput(FD_PITCH),  0.0f);
    EXPECT_FLOAT_EQ(getPsasTrimmingOutput(FD_YAW),    0.0f);
}

TEST(PsasTrimming, SetStateIgnoredWithZeroMask)
{
    setupTrimming(0, 0, 0, 0, 100);
    setPsasTrimmingState(TRIMMING_ADJUSTMENT);
    EXPECT_EQ(getPsasTrimmingState(), TRIMMING_OFF);
}

TEST(PsasTrimming, AdjustmentPicksMaxDeflectionAxis)
{
    setupTrimming(0x07, 1, 100, 50, 100);
    testRcDeflection[FD_ROLL]  =  0.1f;
    testRcDeflection[FD_PITCH] = -0.5f;   // |-50| = 50 → max
    testRcDeflection[FD_YAW]   =  0.2f;

    setPsasTrimmingState(TRIMMING_ADJUSTMENT);

    EXPECT_EQ(getPsasTrimmingState(), TRIMMING_ADJUSTMENT);
    EXPECT_EQ(getPsasTrimmingActiveChannel(), FD_PITCH);
}

TEST(PsasTrimming, AdjustmentIgnoresDisabledAxes)
{
    setupTrimming((1 << FD_ROLL) | (1 << FD_YAW), 1, 100, 50, 100);
    testRcDeflection[FD_ROLL]  = 0.1f;
    testRcDeflection[FD_PITCH] = 0.9f;
    testRcDeflection[FD_YAW]   = 0.3f;

    setPsasTrimmingState(TRIMMING_ADJUSTMENT);

    EXPECT_EQ(getPsasTrimmingActiveChannel(), FD_YAW);
}

TEST(PsasTrimming, AdjustmentAccumulatesOutputWithStick)
{
    // filter k=1 → stickFiltered = deflection * 100 = 50
    // deadband = 1 * 0.1 = 0.1 → effective = 50 - 0.1 = 49.9
    // output += 49.9 * rate(1.0) * dT(0.001) = 0.0499 per step
    setupTrimming(0x07, 1, 100, 50, 100);
    testRcDeflection[FD_ROLL] = 0.5f;
    setPsasTrimmingState(TRIMMING_ADJUSTMENT);

    psasTrimmingUpdate();
    EXPECT_NEAR(getPsasTrimmingOutput(FD_ROLL), 0.0499f, 1e-5f);

    psasTrimmingUpdate();
    EXPECT_NEAR(getPsasTrimmingOutput(FD_ROLL), 0.0998f, 1e-5f);

    for (int i = 0; i < 8; i++) psasTrimmingUpdate();
    EXPECT_NEAR(getPsasTrimmingOutput(FD_ROLL), 0.499f, 1e-4f);
}

TEST(PsasTrimming, AdjustmentRespectsDeadband)
{
    // deadband = 200 * 0.1 = 20; stick = 10 < 20 → no integral
    setupTrimming(0x07, 200, 100, 50, 100);
    testRcDeflection[FD_ROLL] = 0.1f;
    setPsasTrimmingState(TRIMMING_ADJUSTMENT);

    for (int i = 0; i < 100; i++) psasTrimmingUpdate();
    EXPECT_FLOAT_EQ(getPsasTrimmingOutput(FD_ROLL), 0.0f);
}

TEST(PsasTrimming, AdjustmentClampsToOutputRange)
{
    // rate = 10000 * 0.01 = 100; за шаг 100 * 100 * 0.001 = 10
    // limit = 5 → clamped
    setupTrimming(0x07, 1, 10000, 5, 100);
    testRcDeflection[FD_ROLL] = 1.0f;
    setPsasTrimmingState(TRIMMING_ADJUSTMENT);

    for (int i = 0; i < 10; i++) psasTrimmingUpdate();
    EXPECT_NEAR(getPsasTrimmingOutput(FD_ROLL), 5.0f, 1e-5f);
}

TEST(PsasTrimming, FixStateHoldsOutput)
{
    setupTrimming(0x07, 1, 100, 50, 100);
    testRcDeflection[FD_ROLL] = 0.5f;
    setPsasTrimmingState(TRIMMING_ADJUSTMENT);
    for (int i = 0; i < 10; i++) psasTrimmingUpdate();
    const float accumulated = getPsasTrimmingOutput(FD_ROLL);
    ASSERT_GT(accumulated, 0.0f);

    setPsasTrimmingState(TRIMMING_FIX);
    for (int i = 0; i < 100; i++) psasTrimmingUpdate();
    EXPECT_FLOAT_EQ(getPsasTrimmingOutput(FD_ROLL), accumulated);
}

TEST(PsasTrimming, OffStateDecaysOutput)
{
    // tauReset = 100 * 0.001 = 0.1 s
    // OFF state decays toward neutralPos, not toward zero:
    //   output -= (output - neutralPos) / tauReset * dT
    //   => output = neutralPos + (initial - neutralPos) * 0.99^100
    // With neutralPos == 0 this is indistinguishable from decay-to-zero,
    // so a nonzero neutral is required to actually exercise the new behavior.
    setupTrimming(0x07, 1, 100, 50, 100);
    psasTrimmingData.neutralPos[FD_ROLL] = 0.1f;
    testRcDeflection[FD_ROLL] = 0.5f;
    setPsasTrimmingState(TRIMMING_ADJUSTMENT);
    for (int i = 0; i < 10; i++) psasTrimmingUpdate();
    const float initial = getPsasTrimmingOutput(FD_ROLL);
    ASSERT_GT(initial, psasTrimmingData.neutralPos[FD_ROLL]);

    setPsasTrimmingState(TRIMMING_OFF);
    for (int i = 0; i < 100; i++) psasTrimmingUpdate();

    const float expected = psasTrimmingData.neutralPos[FD_ROLL]
                         + (initial - psasTrimmingData.neutralPos[FD_ROLL]) * powf(0.99f, 100.0f);
    EXPECT_NEAR(getPsasTrimmingOutput(FD_ROLL), expected, 1e-4f);
    EXPECT_LT(getPsasTrimmingOutput(FD_ROLL), initial);
    EXPECT_GT(getPsasTrimmingOutput(FD_ROLL), psasTrimmingData.neutralPos[FD_ROLL]);
}

TEST(PsasTrimming, InitAppliesClampedNonzeroNeutralPositions)
{
    // Nonzero neutral positions are applied to enabled axes and clamped to
    // the output range; disabled axes stay at zero.
    setupTrimming(0x07, 1, 100, 50, 100);
    psasTrimmingData.output[FD_ROLL]  = 1.0f;
    psasTrimmingData.output[FD_PITCH] = 2.0f;
    psasTrimmingData.output[FD_YAW]   = 3.0f;

    psasProfile_t profile = {};
    profile.psas_trim_enabled_mask = 0x05; // ROLL | YAW
    profile.psas_trim_lowpass_time = 0;
    profile.psas_trim_limit        = 10;
    profile.psas_trim_neutral[FD_ROLL]  =  4.0f;  // within range → kept
    profile.psas_trim_neutral[FD_PITCH] =  8.0f;  // disabled → ignored
    profile.psas_trim_neutral[FD_YAW]   = 20.0f;  // clamped to +10

    psasTrimmingInit(&profile);

    EXPECT_FLOAT_EQ(getPsasTrimmingOutput(FD_ROLL),   4.0f);
    EXPECT_FLOAT_EQ(getPsasTrimmingOutput(FD_PITCH),  0.0f);
    EXPECT_FLOAT_EQ(getPsasTrimmingOutput(FD_YAW),   10.0f);
}

// Roll trim must not feed the roll-to-yaw cross-link: adverse yaw follows
// the roll rate, not a static aileron deflection. A centered stick with a
// nonzero (profile-configured) roll trim produces trimming != 0 but a zero
// cross-link, while a deflected stick still produces a nonzero cross-link.
TEST_F(PsasTest, RollToYawCrossLinkUsesStickNotTrim)
{
    configureLiftEstimation();
    profile.psas_roll_yaw_clift_start = 0;
    profile.psas_roll_yaw_clift_stop = 10;
    profile.psas_roll_to_yaw_link = 200;
    // Configure roll trim through the profile: psasTrimmingInit() (called by
    // startPsas()) overwrites output[] with neutralPos[], so writing
    // psasTrimmingData.output directly beforehand would be discarded.
    profile.psas_trim_enabled_mask = 1 << FD_ROLL;
    profile.psas_trim_neutral[FD_ROLL] = 20.0f;

    // Switch AoA limiter on
    profile.psas_aoa_limiter_gain = 100;
    aoaLimiterSwitch = true;

    testStickWithCurves[FD_ROLL] = 0.0f; // centered stick
    startPsas();

    runPsasForTicks(3100); // lift coefficient becomes valid

    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    ASSERT_EQ(psasData.pitch.aoaLimiterState, LIMITER_ON); // lift coef is valid
    ASSERT_NE(psasData.roll.trimming, 0.0f);               // trim is actually applied
    EXPECT_FLOAT_EQ(psasData.yaw.rollToYawCrossLink, 0.0f);

    // A deflected stick must still produce a cross-link.
    testStickWithCurves[FD_ROLL] = 0.5f;
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_NE(psasData.yaw.rollToYawCrossLink, 0.0f);
}

// If failsafe stage 2 activates before the RX task clears PSAS_MODE, both
// flags are set at once. PSAS must not route servo commands in that window;
// after failsafe recovery it must resume normally.
TEST_F(PsasTest, FailsafeClearsPsasOwnershipWithoutWaitingForRx)
{
    startPsas();
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);

    // RX task has not yet cleared PSAS_MODE, but stage 2 failsafe is active.
    flightModeFlags = PSAS_MODE | FAILSAFE_MODE;
    EXPECT_EQ(psasHandleMode(), PSAS_FINISHED);

    // Cleanup ran: outputs are zeroed and PSAS is no longer active.
    EXPECT_FLOAT_EQ(psasData.roll.Sum, 0.0f);
    EXPECT_FLOAT_EQ(psasData.pitch.Sum, 0.0f);
    EXPECT_FLOAT_EQ(psasData.yaw.Sum, 0.0f);

    // While failsafe persists, PSAS stays off even with PSAS_MODE set.
    EXPECT_EQ(psasHandleMode(), PSAS_OFF);

    // Failsafe recovery: PSAS resumes with the normal selection.
    flightModeFlags = PSAS_MODE;
    EXPECT_EQ(psasHandleMode(), PSAS_WORK);
}

// A disarmed PSAS start during active failsafe must not produce PSAS_WORK.
TEST_F(PsasTest, FailsafeBlocksPsasEntry)
{
    flightModeFlags = PSAS_MODE | FAILSAFE_MODE;
    EXPECT_EQ(psasHandleMode(), PSAS_OFF);

    flightModeFlags = PSAS_MODE;
    EXPECT_EQ(psasHandleMode(), PSAS_WORK);
}

// Leaving PSAS must reset the trim stick filter so a stale state does not
// add trim on re-entry. The filter needs a nonzero delay for this to be
// observable: a gain of 1.0 discards history on the first update.
TEST_F(PsasTest, PsasExitResetsStickFiltersPreventsStaleTrim)
{
    // Enable trimming and give the stick filter a real time constant so its
    // state persists between updates.
    profile.psas_trim_enabled_mask = 1 << FD_ROLL;
    profile.psas_trim_lowpass_time = 500;   // ms
    profile.psas_trim_rate = 100;           // 1.0
    profile.psas_trim_deadband = 1;         // 0.1%
    profile.psas_trim_limit = 50;
    profile.psas_trim_tau_reset = 100;      // ms
    startPsas();
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    setPsasTrimmingState(TRIMMING_ADJUSTMENT);

    // Build up filter history with a half-stick input.
    testRcDeflection[FD_ROLL] = 0.5f;
    for (int i = 0; i < 500; i++) {
        psasHandleMode();   // drives psasTrimmingUpdate()
    }
    const float accumulated = getPsasTrimmingOutput(FD_ROLL);
    ASSERT_GT(accumulated, 0.0f);

    // Leave PSAS while still in ADJUSTMENT.
    flightModeFlags = 0;
    ASSERT_EQ(psasHandleMode(), PSAS_FINISHED);

    // Center the stick and wait: without a filter reset, the stale state
    // would still exceed the deadband on re-entry.
    testRcDeflection[FD_ROLL] = 0.0f;

    // Re-enter PSAS and run the same number of updates.
    flightModeFlags = PSAS_MODE;
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    for (int i = 0; i < 500; i++) {
        psasHandleMode();
    }

    // With the reset in place, centered input adds no trim.
    EXPECT_FLOAT_EQ(getPsasTrimmingOutput(FD_ROLL), accumulated);
}

// TRIMMING_FIX must keep the held output across the filter reset.
TEST(PsasTrimming, ResetStickFiltersKeepsHeldOutputInFix)
{
    setupTrimming(0x07, 1, 100, 50, 100);
    testRcDeflection[FD_ROLL] = 0.5f;
    setPsasTrimmingState(TRIMMING_ADJUSTMENT);
    for (int i = 0; i < 10; i++) psasTrimmingUpdate();
    setPsasTrimmingState(TRIMMING_FIX);
    const float held = getPsasTrimmingOutput(FD_ROLL);

    psasTrimmingResetStickFilters();
    for (int i = 0; i < 100; i++) psasTrimmingUpdate();
    EXPECT_FLOAT_EQ(getPsasTrimmingOutput(FD_ROLL), held);
}

// If the pilot selects OFF while PSAS is inactive, a held FIX trim must not
// be re-applied and decayed on re-entry.
TEST_F(PsasTest, OffSelectedOutsidePsasDropsHeldTrimOnReentry)
{
    profile.psas_trim_enabled_mask = 1 << FD_ROLL;
    profile.psas_trim_neutral[FD_ROLL] = 15.0f;   // nonzero neutral: distinguishes reset-to-neutral from reset-to-zero
    startPsas();
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);

    // Accumulate some trim and hold it in FIX.
    psasTrimmingData.output[FD_ROLL] = 20.0f;
    setPsasTrimmingState(TRIMMING_FIX);
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);

    // Leave PSAS: FIX output is retained by the exit cleanup.
    flightModeFlags = 0;
    ASSERT_EQ(psasHandleMode(), PSAS_FINISHED);
    EXPECT_FLOAT_EQ(psasTrimmingData.output[FD_ROLL], 20.0f);

    // Pilot selects OFF while PSAS is inactive (output still held).
    setPsasTrimmingState(TRIMMING_OFF);
    EXPECT_FLOAT_EQ(psasTrimmingData.output[FD_ROLL], 20.0f);

    // Re-enter PSAS: output must be reset to the configured neutral before
    // the first update. The neutral is nonzero, so a reset to zero fails here.
    flightModeFlags = PSAS_MODE;
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_FLOAT_EQ(psasTrimmingData.output[FD_ROLL], 15.0f);
    EXPECT_FLOAT_EQ(psasTrimmingData.output[FD_ROLL],
                    psasTrimmingData.neutralPos[FD_ROLL]);
}

// TRIMMING_FIX selected outside PSAS must keep the held output on re-entry.
TEST_F(PsasTest, FixSelectedOutsidePsasKeepsHeldTrimOnReentry)
{
    profile.psas_trim_enabled_mask = 1 << FD_ROLL;
    startPsas();
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);

    psasTrimmingData.output[FD_ROLL] = 20.0f;
    setPsasTrimmingState(TRIMMING_FIX);
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);

    flightModeFlags = 0;
    ASSERT_EQ(psasHandleMode(), PSAS_FINISHED);

    // Nonzero PID sum on re-entry: held trim must win.
    pidData[FD_ROLL].Sum = 500.0f;
    psasNotifyPidPassStick(FD_ROLL, 0.0f, mockMicros);
    flightModeFlags = PSAS_MODE;
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_FLOAT_EQ(psasTrimmingData.output[FD_ROLL], 20.0f);
}

// A profile change that disables the active ADJUSTMENT axis must re-pick
// among enabled axes and keep ADJUSTMENT, not fall back to OFF.
TEST(PsasTrimming, InitRePicksAxisWhenActiveAxisDisabled)
{
    setupTrimming(0x07, 1, 100, 50, 100);
    psasTrimmingData.state = TRIMMING_ADJUSTMENT;
    psasTrimmingData.activeAxis = FD_PITCH;  // will be disabled below
    testRcDeflection[FD_ROLL] = 0.3f;        // enabled, non-zero

    psasProfile_t profile = {};
    profile.psas_trim_enabled_mask = 1 << FD_ROLL;  // PITCH disabled
    profile.psas_trim_lowpass_time = 0;
    profile.psas_trim_limit = 50;

    psasTrimmingInit(&profile);

    EXPECT_EQ(getPsasTrimmingState(), TRIMMING_ADJUSTMENT);
    EXPECT_EQ(getPsasTrimmingActiveChannel(), FD_ROLL);
}

// Lowering the trim limit must clamp a held FIX output.
TEST(PsasTrimming, InitClampsHeldFixOutputToNewLimit)
{
    setupTrimming(0x07, 1, 100, 50, 100);
    psasTrimmingData.state = TRIMMING_FIX;
    psasTrimmingData.output[FD_ROLL] = 40.0f;

    psasProfile_t profile = {};
    profile.psas_trim_enabled_mask = 1 << FD_ROLL;
    profile.psas_trim_lowpass_time = 0;
    profile.psas_trim_limit = 10;

    psasTrimmingInit(&profile);

    EXPECT_EQ(getPsasTrimmingState(), TRIMMING_FIX);
    EXPECT_FLOAT_EQ(getPsasTrimmingOutput(FD_ROLL), 10.0f);
}

// A disabled axis must not leak a held FIX output into psasData.
TEST(PsasTrimming, InitZeroesOutputForDisabledAxisInFix)
{
    setupTrimming(0x07, 1, 100, 50, 100);
    psasTrimmingData.state = TRIMMING_FIX;
    psasTrimmingData.output[FD_PITCH] = 30.0f;

    psasProfile_t profile = {};
    profile.psas_trim_enabled_mask = 1 << FD_ROLL;  // PITCH disabled
    profile.psas_trim_lowpass_time = 0;
    profile.psas_trim_limit = 50;

    psasTrimmingInit(&profile);

    EXPECT_FLOAT_EQ(getPsasTrimmingOutput(FD_PITCH), 0.0f);
}

// A quick ADJUSTMENT off/on toggle cycles to the next enabled axis instead of
// re-picking by stick deflection.
TEST(PsasTrimming, AdjustmentFastToggleCyclesToNextEnabledAxis)
{
    setupTrimming(0x07, 1, 100, 50, 100);
    testRcDeflection[FD_PITCH] = 0.5f;

    setPsasTrimmingState(TRIMMING_ADJUSTMENT);
    ASSERT_EQ(getPsasTrimmingActiveChannel(), FD_PITCH);

    setPsasTrimmingState(TRIMMING_OFF);
    testRcDeflection[FD_PITCH] = 0.0f;
    setPsasTrimmingState(TRIMMING_ADJUSTMENT);

    EXPECT_EQ(getPsasTrimmingState(), TRIMMING_ADJUSTMENT);
    EXPECT_EQ(getPsasTrimmingActiveChannel(), FD_YAW);
}

// A quick toggle ignores a deflected stick: intent is expressed by the toggle.
TEST(PsasTrimming, AdjustmentFastToggleCyclesIgnoringStick)
{
    setupTrimming(0x07, 1, 100, 50, 100);
    testRcDeflection[FD_PITCH] = 0.5f;

    setPsasTrimmingState(TRIMMING_ADJUSTMENT);
    ASSERT_EQ(getPsasTrimmingActiveChannel(), FD_PITCH);

    setPsasTrimmingState(TRIMMING_OFF);
    // Stick still hard on PITCH; the quick toggle must still advance to YAW.
    setPsasTrimmingState(TRIMMING_ADJUSTMENT);

    EXPECT_EQ(getPsasTrimmingActiveChannel(), FD_YAW);
}

// After the cycle timeout has elapsed, the entry falls back to pick-by-stick.
TEST(PsasTrimming, AdjustmentSlowTogglePicksByStick)
{
    setupTrimming(0x07, 1, 100, 50, 100);
    testRcDeflection[FD_PITCH] = 0.5f;

    setPsasTrimmingState(TRIMMING_ADJUSTMENT);
    ASSERT_EQ(getPsasTrimmingActiveChannel(), FD_PITCH);

    setPsasTrimmingState(TRIMMING_OFF);
    mockMicros += 2000000;  // 2 s > 1.5 s timeout

    testRcDeflection[FD_PITCH] = 0.0f;
    testRcDeflection[FD_ROLL]  = 0.5f;
    setPsasTrimmingState(TRIMMING_ADJUSTMENT);

    EXPECT_EQ(getPsasTrimmingActiveChannel(), FD_ROLL);
}

// The first ever entry into ADJUSTMENT has no recorded exit and picks by stick.
TEST(PsasTrimming, AdjustmentFirstEntryPicksByStick)
{
    setupTrimming(0x07, 1, 100, 50, 100);
    testRcDeflection[FD_YAW] = 0.3f;

    ASSERT_FALSE(psasTrimmingData.hasLastAdjustExit);
    setPsasTrimmingState(TRIMMING_ADJUSTMENT);

    EXPECT_EQ(getPsasTrimmingActiveChannel(), FD_YAW);
    EXPECT_FALSE(psasTrimmingData.hasLastAdjustExit);
}

// Fast-toggle cycling skips axes disabled in the enabled mask.
TEST(PsasTrimming, AdjustmentCycleSkipsDisabledAxes)
{
    setupTrimming((1 << FD_ROLL) | (1 << FD_YAW), 1, 100, 50, 100);
    testRcDeflection[FD_ROLL] = 0.5f;

    setPsasTrimmingState(TRIMMING_ADJUSTMENT);
    ASSERT_EQ(getPsasTrimmingActiveChannel(), FD_ROLL);

    setPsasTrimmingState(TRIMMING_OFF);
    setPsasTrimmingState(TRIMMING_ADJUSTMENT);

    // PITCH is disabled, so ROLL -> YAW.
    EXPECT_EQ(getPsasTrimmingActiveChannel(), FD_YAW);
}

// With only one axis enabled, cycling leaves the active axis unchanged.
TEST(PsasTrimming, AdjustmentCycleSingleEnabledAxisIsNoop)
{
    setupTrimming(1 << FD_PITCH, 1, 100, 50, 100);
    testRcDeflection[FD_PITCH] = 0.5f;

    setPsasTrimmingState(TRIMMING_ADJUSTMENT);
    ASSERT_EQ(getPsasTrimmingActiveChannel(), FD_PITCH);

    setPsasTrimmingState(TRIMMING_OFF);
    setPsasTrimmingState(TRIMMING_ADJUSTMENT);

    EXPECT_EQ(getPsasTrimmingActiveChannel(), FD_PITCH);
}

// Cycling wraps around: YAW -> ROLL.
TEST(PsasTrimming, AdjustmentCycleWrapsAround)
{
    setupTrimming(0x07, 1, 100, 50, 100);
    testRcDeflection[FD_YAW] = 0.5f;

    setPsasTrimmingState(TRIMMING_ADJUSTMENT);
    ASSERT_EQ(getPsasTrimmingActiveChannel(), FD_YAW);

    setPsasTrimmingState(TRIMMING_OFF);
    setPsasTrimmingState(TRIMMING_ADJUSTMENT);

    EXPECT_EQ(getPsasTrimmingActiveChannel(), FD_ROLL);
}

// Cycle starts from the axis last selected, whether by stick or by a previous
// cycle, not from a fixed default.
TEST(PsasTrimming, AdjustmentCycleStartsFromLastPickedAxis)
{
    setupTrimming(0x07, 1, 100, 50, 100);
    testRcDeflection[FD_PITCH] = 0.5f;
    setPsasTrimmingState(TRIMMING_ADJUSTMENT);
    ASSERT_EQ(getPsasTrimmingActiveChannel(), FD_PITCH);

    // Slow re-entry picks ROLL by stick.
    setPsasTrimmingState(TRIMMING_OFF);
    mockMicros += 2000000;
    testRcDeflection[FD_PITCH] = 0.0f;
    testRcDeflection[FD_ROLL]  = 0.5f;
    setPsasTrimmingState(TRIMMING_ADJUSTMENT);
    ASSERT_EQ(getPsasTrimmingActiveChannel(), FD_ROLL);

    // Fast re-entry must advance from ROLL (the last picked axis), not from the
    // first-enabled axis, so the result is PITCH, not ROLL again.
    setPsasTrimmingState(TRIMMING_OFF);
    testRcDeflection[FD_ROLL] = 0.0f;
    setPsasTrimmingState(TRIMMING_ADJUSTMENT);
    EXPECT_EQ(getPsasTrimmingActiveChannel(), FD_PITCH);
}

// ADJUSTMENT -> FIX -> ADJUSTMENT also counts as leaving ADJUSTMENT, so a quick
// detour through FIX cycles the axis as well.
TEST(PsasTrimming, AdjustmentFastToggleThroughFixCycles)
{
    setupTrimming(0x07, 1, 100, 50, 100);
    testRcDeflection[FD_ROLL] = 0.5f;

    setPsasTrimmingState(TRIMMING_ADJUSTMENT);
    ASSERT_EQ(getPsasTrimmingActiveChannel(), FD_ROLL);

    setPsasTrimmingState(TRIMMING_FIX);
    setPsasTrimmingState(TRIMMING_ADJUSTMENT);

    EXPECT_EQ(getPsasTrimmingActiveChannel(), FD_PITCH);
}

// Entry offset converts the last PID sum to PSAS percent and applies it as
// trimmer output. Stick centered, trimming enabled on pitch, limit allows
// the full range.
TEST_F(PsasTest, EntryOffsetBumplessWithCenteredStick)
{
    profile.psas_trim_enabled_mask = 1 << FD_PITCH;
    profile.psas_trim_limit = 100;
    pidData[FD_PITCH].Sum = 350.0f;   // pidSumToPsasPercent(350) = 49

    startPsas();
    psasNotifyPidPassStick(FD_PITCH, 0.0f, mockMicros);  // PID pass saw centered stick
    setPsasTrimmingState(TRIMMING_FIX);  // freeze trimmer before first update
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);

    EXPECT_FLOAT_EQ(psasData.pitch.pilot, 0.0f);
    EXPECT_FLOAT_EQ(psasData.pitch.trimming, pidSumToPsasPercent(350.0f));
    EXPECT_FLOAT_EQ(psasData.pitch.Sum, pidSumToPsasPercent(350.0f));
}

// Full-scale PID sum 500 (default pidSumLimit) maps to 70 PSAS percent,
// which is within psas_trim_limit = 100 and not clamped.
TEST_F(PsasTest, EntryOffsetConvertsPidUnitsToPsasPercent)
{
    profile.psas_trim_enabled_mask = 1 << FD_PITCH;
    profile.psas_trim_limit = 100;
    pidData[FD_PITCH].Sum = 500.0f;

    startPsas();
    psasNotifyPidPassStick(FD_PITCH, 0.0f, mockMicros);  // PID pass saw centered stick
    setPsasTrimmingState(TRIMMING_FIX);
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);

    EXPECT_FLOAT_EQ(psasData.pitch.trimming, 70.0f);
    EXPECT_FLOAT_EQ(psasData.pitch.Sum, 70.0f);
}

// Entry offset is clamped to ±psas_trim_limit after conversion.
TEST_F(PsasTest, EntryOffsetClampedToTrimLimit)
{
    profile.psas_trim_enabled_mask = 1 << FD_PITCH;
    profile.psas_trim_limit = 20;
    pidData[FD_PITCH].Sum = 500.0f;

    startPsas();
    psasNotifyPidPassStick(FD_PITCH, 0.0f, mockMicros);
    setPsasTrimmingState(TRIMMING_FIX);
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);

    EXPECT_FLOAT_EQ(psasData.pitch.trimming, 20.0f);
    EXPECT_FLOAT_EQ(psasData.pitch.Sum, 20.0f);
}

// Entry offset applies only to axes with trimming enabled.
TEST_F(PsasTest, EntryOffsetAppliedToEnabledAxesOnly)
{
    profile.psas_trim_enabled_mask = 1 << FD_PITCH;
    profile.psas_trim_limit = 100;
    pidData[FD_ROLL].Sum = 350.0f;
    pidData[FD_PITCH].Sum = 350.0f;

    startPsas();
    psasNotifyPidPassStick(FD_ROLL, 0.0f, mockMicros);
    psasNotifyPidPassStick(FD_PITCH, 0.0f, mockMicros);
    setPsasTrimmingState(TRIMMING_FIX);
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);

    EXPECT_FLOAT_EQ(psasData.roll.trimming, 0.0f);
    EXPECT_FLOAT_EQ(psasData.pitch.trimming, pidSumToPsasPercent(350.0f));
}

// PID pass saw the stick deflected on pitch: offset is skipped on that axis.
TEST_F(PsasTest, EntryOffsetSkippedWhenStickDeflected)
{
    profile.psas_trim_enabled_mask = 1 << FD_PITCH;
    profile.psas_trim_limit = 100;
    profile.psas_trim_deadband = 25;  // 2.5%
    testStickWithCurves[FD_PITCH] = 0.5f;
    pidData[FD_PITCH].Sum = 350.0f;

    startPsas();
    psasNotifyPidPassStick(FD_PITCH, 50.0f, mockMicros);  // PID pass saw deflected stick
    setPsasTrimmingState(TRIMMING_FIX);
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);

    EXPECT_FLOAT_EQ(psasData.pitch.pilot, 50.0f);
    EXPECT_FLOAT_EQ(psasData.pitch.trimming, 0.0f);   // skipped
    EXPECT_FLOAT_EQ(psasData.pitch.Sum, 50.0f);
}

// Entry offset applies when the stick is within the deadband.
TEST_F(PsasTest, EntryOffsetAppliedWhenStickWithinDeadband)
{
    profile.psas_trim_enabled_mask = 1 << FD_PITCH;
    profile.psas_trim_limit = 100;
    profile.psas_trim_deadband = 25;  // 2.5%
    testStickWithCurves[FD_PITCH] = 0.02f;
    pidData[FD_PITCH].Sum = 350.0f;

    startPsas();
    psasNotifyPidPassStick(FD_PITCH, 2.0f, mockMicros);   // 2% < 2.5%
    setPsasTrimmingState(TRIMMING_FIX);
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);

    EXPECT_FLOAT_EQ(psasData.pitch.trimming, pidSumToPsasPercent(350.0f));
}

// Per-axis check: roll centered (offset applied), pitch deflected (skipped).
TEST_F(PsasTest, EntryOffsetPerAxisStickCheck)
{
    profile.psas_trim_enabled_mask = (1 << FD_ROLL) | (1 << FD_PITCH);
    profile.psas_trim_limit = 100;
    profile.psas_trim_deadband = 25;
    testStickWithCurves[FD_PITCH] = 0.5f;
    pidData[FD_ROLL].Sum = 350.0f;
    pidData[FD_PITCH].Sum = 350.0f;

    startPsas();
    psasNotifyPidPassStick(FD_ROLL, 0.0f, mockMicros);
    psasNotifyPidPassStick(FD_PITCH, 50.0f, mockMicros);
    setPsasTrimmingState(TRIMMING_FIX);
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);

    EXPECT_FLOAT_EQ(psasData.roll.trimming, pidSumToPsasPercent(350.0f));
    EXPECT_FLOAT_EQ(psasData.pitch.trimming, 0.0f);
}

// Entry offset is applied once per entry, not re-applied on later cycles.
TEST_F(PsasTest, EntryOffsetAppliedOncePerEntry)
{
    profile.psas_trim_enabled_mask = 1 << FD_PITCH;
    profile.psas_trim_limit = 100;
    pidData[FD_PITCH].Sum = 350.0f;

    startPsas();
    psasNotifyPidPassStick(FD_PITCH, 0.0f, mockMicros);
    setPsasTrimmingState(TRIMMING_FIX);
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_FLOAT_EQ(psasData.pitch.trimming, pidSumToPsasPercent(350.0f));

    pidData[FD_PITCH].Sum = 500.0f;
    testStickWithCurves[FD_PITCH] = 0.5f;
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_FLOAT_EQ(psasData.pitch.trimming, pidSumToPsasPercent(350.0f));
    EXPECT_FLOAT_EQ(psasData.pitch.Sum,
                    pidSumToPsasPercent(350.0f) + 50.0f);
}

// Re-entry preserves the held FIX trim; the new PID sum does not overwrite it.
TEST_F(PsasTest, EntryOffsetNotRecomputedOnReentry)
{
    profile.psas_trim_enabled_mask = 1 << FD_PITCH;
    profile.psas_trim_limit = 100;
    pidData[FD_PITCH].Sum = 350.0f;

    startPsas();
    psasNotifyPidPassStick(FD_PITCH, 0.0f, mockMicros);
    setPsasTrimmingState(TRIMMING_FIX);
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);
    EXPECT_FLOAT_EQ(psasData.pitch.trimming, pidSumToPsasPercent(350.0f));

    flightModeFlags = 0;
    ASSERT_EQ(psasHandleMode(), PSAS_FINISHED);

    // New PID sum 500 -> 70 PSAS percent. Held 49 must be preserved.
    pidData[FD_PITCH].Sum = 500.0f;
    psasNotifyPidPassStick(FD_PITCH, 0.0f, mockMicros);
    flightModeFlags = PSAS_MODE;
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);

    EXPECT_FLOAT_EQ(psasData.pitch.trimming, pidSumToPsasPercent(350.0f));
}

// Zero PID sum does not overwrite a configured profile neutral.
// (Already passes; FIX added for determinism.)
TEST_F(PsasTest, EntryOffsetZeroKeepsProfileNeutral)
{
    profile.psas_trim_enabled_mask = 1 << FD_PITCH;
    profile.psas_trim_limit = 100;
    profile.psas_trim_neutral[FD_PITCH] = 15.0f;
    pidData[FD_PITCH].Sum = 0.0f;

    startPsas();
    psasNotifyPidPassStick(FD_PITCH, 0.0f, mockMicros);
    setPsasTrimmingState(TRIMMING_FIX);
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);

    EXPECT_FLOAT_EQ(psasData.pitch.trimming, 15.0f);
}

// In OFF state the entry offset is applied on entry and then decays toward
// neutral over psas_trim_tau_reset. Unlike the FIX tests above, this exercises
// the OFF-state decay path of psasTrimmingUpdate().
TEST_F(PsasTest, EntryOffsetDecaysToNeutralInOffState)
{
    profile.psas_trim_enabled_mask = 1 << FD_PITCH;
    profile.psas_trim_limit = 100;
    profile.psas_trim_tau_reset = 100;
    pidData[FD_PITCH].Sum = 500.0f;

    startPsas();
    psasNotifyPidPassStick(FD_PITCH, 0.0f, mockMicros);
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);

    EXPECT_NEAR(psasData.pitch.trimming, 69.3f, 1e-4f);

    for (int i = 0; i < 1000; i++) {
        psasHandleMode();
    }
    EXPECT_NEAR(psasData.pitch.trimming, 0.0f, 0.01f);
}

// Entry offset is the starting point of the ADJUSTMENT integrator: with the
// stick centered the integrator adds nothing, so the trimmer holds the entry
// value (unlike OFF, where it would decay).
TEST_F(PsasTest, EntryOffsetIsStartingPointInAdjustment)
{
    profile.psas_trim_enabled_mask = 1 << FD_PITCH;
    profile.psas_trim_limit = 100;
    profile.psas_trim_deadband = 25;
    pidData[FD_PITCH].Sum = 350.0f;

    startPsas();
    psasNotifyPidPassStick(FD_PITCH, 0.0f, mockMicros);
    setPsasTrimmingState(TRIMMING_ADJUSTMENT);
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);

    EXPECT_FLOAT_EQ(psasData.pitch.trimming, pidSumToPsasPercent(350.0f));

    for (int i = 0; i < 10; i++) {
        psasHandleMode();
    }
    EXPECT_FLOAT_EQ(psasData.pitch.trimming, pidSumToPsasPercent(350.0f));
}

// The gate must use the deflection that produced the PID sum, not the current
// stick position: a stick release between the PID pass and PSAS entry must not
// let a maneuver through.
TEST_F(PsasTest, EntryOffsetRejectedWhenPidPassStickWasDeflected)
{
    profile.psas_trim_enabled_mask = 1 << FD_PITCH;
    profile.psas_trim_limit = 100;
    profile.psas_trim_deadband = 25;
    pidData[FD_PITCH].Sum = 350.0f;

    startPsas();
    psasNotifyPidPassStick(FD_PITCH, 50.0f, mockMicros);  // PID pass saw stick deflected
    testRcDeflection[FD_PITCH] = 0.0f;                    // stick released now
    setPsasTrimmingState(TRIMMING_FIX);
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);

    EXPECT_FLOAT_EQ(psasData.pitch.trimming, 0.0f);   // rejected
}

// With RC smoothing enabled, a released stick leaves a nonzero filtered
// setpoint. The gate must reject the offset while the timeout is active.
TEST_F(PsasTest, EntryOffsetRejectedAfterStickReleaseWithRcSmoothing)
{
    profile.psas_trim_enabled_mask = 1 << FD_PITCH;
    profile.psas_trim_limit = 100;
    profile.psas_trim_deadband = 25;  // 2.5%
    pidData[FD_PITCH].Sum = 350.0f;

    startPsas();
    psasNotifyPidPassStick(FD_PITCH, 50.0f, mockMicros);  // stick deflected, timer starts
    mockMicros += 10000;                                  // 10 ms later, within 50 ms timeout
    psasNotifyPidPassStick(FD_PITCH, 0.0f, mockMicros);   // stick centered now
    setPsasTrimmingState(TRIMMING_FIX);
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);

    EXPECT_FLOAT_EQ(psasData.pitch.trimming, 0.0f);   // rejected
}

// After the timeout expires, a centered stick is accepted.
TEST_F(PsasTest, EntryOffsetAcceptedAfterStickTimeout)
{
    profile.psas_trim_enabled_mask = 1 << FD_PITCH;
    profile.psas_trim_limit = 100;
    profile.psas_trim_deadband = 25;
    pidData[FD_PITCH].Sum = 350.0f;

    startPsas();
    psasNotifyPidPassStick(FD_PITCH, 50.0f, mockMicros);
    mockMicros += PSAS_STICK_TIMEOUT_US + 1;              // past the timeout
    psasNotifyPidPassStick(FD_PITCH, 0.0f, mockMicros);
    setPsasTrimmingState(TRIMMING_FIX);
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);

    EXPECT_FLOAT_EQ(psasData.pitch.trimming, pidSumToPsasPercent(350.0f));  // accepted
}

// A retained pidData.Sum from a deflected PID pass must not become trim if
// psasInit() runs before the first PSAS pass (e.g. a disarmed MSP refresh).
// psasInit() invalidates the eligibility, so the entry offset is rejected
// until a new PID pass records the stick state.
TEST_F(PsasTest, RetainedPidSumRejectedAfterPsasInitWithoutNewPidPass)
{
    profile.psas_trim_enabled_mask = 1 << FD_PITCH;
    profile.psas_trim_limit = 100;
    profile.psas_trim_deadband = 25;
    pidData[FD_PITCH].Sum = 350.0f;

    // Deflected PID pass recorded rejecting eligibility.
    psasNotifyPidPassStick(FD_PITCH, 50.0f, mockMicros);
    // Disarmed MSP refresh calls psasInit() before the first PSAS pass.
    psasInit(currentPsasProfile);
    flightModeFlags = PSAS_MODE;
    setPsasTrimmingState(TRIMMING_FIX);
    ASSERT_EQ(psasHandleMode(), PSAS_WORK);

    // Eligibility was invalidated by psasInit(); the retained sum is not used.
    EXPECT_FLOAT_EQ(psasData.pitch.trimming, 0.0f);
}

TEST(PsasTrimming, InitAppliesNeutralToNewlyEnabledAxisInFix)
{
    setupTrimming(1 << FD_ROLL, 1, 100, 50, 100);
    psasTrimmingData.state = TRIMMING_FIX;
    psasTrimmingData.output[FD_ROLL]  = 20.0f;
    psasTrimmingData.output[FD_PITCH] = 0.0f;  // was disabled

    psasProfile_t profile = {};
    profile.psas_trim_enabled_mask = (1 << FD_ROLL) | (1 << FD_PITCH);
    profile.psas_trim_lowpass_time = 0;
    profile.psas_trim_limit = 50;
    profile.psas_trim_neutral[FD_PITCH] = 15.0f;

    psasTrimmingInit(&profile);

    EXPECT_EQ(getPsasTrimmingState(), TRIMMING_FIX);
    EXPECT_FLOAT_EQ(getPsasTrimmingOutput(FD_ROLL), 20.0f);   // held trim kept
    EXPECT_FLOAT_EQ(getPsasTrimmingOutput(FD_PITCH), 15.0f);  // newly enabled → neutral
}
