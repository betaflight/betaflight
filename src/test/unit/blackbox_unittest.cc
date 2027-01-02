/*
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
#include <string.h>

extern "C" {
    #include "platform.h"

    #include "build/debug.h"

    #include "blackbox/blackbox.h"
    #include "blackbox/blackbox_fielddefs.h"
    #include "common/utils.h"

    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "pg/rx.h"
    #include "pg/motor.h"

    #include "drivers/accgyro/accgyro.h"
    #include "drivers/accgyro/gyro_sync.h"
    #include "drivers/serial.h"

    #include "flight/failsafe.h"
    #include "flight/mixer.h"
    #include "flight/pid.h"
    #include "flight/pid_init.h"

    #include "fc/rc_controls.h"
    #include "fc/rc_modes.h"

    #include "io/gps.h"
    #include "io/serial.h"

    #include "rx/rx.h"

    #include "build/version.h"
    #include "cli/settings.h"
    #include "config/config.h"
    #include "config/feature.h"
    #include "fc/controlrate_profile.h"
    #include "fc/core.h"
    #include "flight/imu.h"
    #include "flight/position.h"
    #include "flight/servos.h"
    #include "pg/autopilot.h"
    #include "pg/pilot.h"
    #include "sensors/acceleration.h"
    #include "sensors/barometer.h"
    #include "sensors/battery.h"
    #include "sensors/compass.h"
    #include "sensors/current.h"
    #include "sensors/gyro.h"
    #include "sensors/voltage.h"

    extern int16_t blackboxIInterval;
    extern int16_t blackboxPInterval;
    extern int32_t blackboxSInterval;
    extern int32_t blackboxSlowFrameIterationTimer;
    void blackboxLogIteration(timeUs_t currentTimeUs);
    bool blackboxShouldLogPFrame(void);
    bool blackboxShouldLogIFrame(void);
    bool blackboxShouldLogGpsHomeFrame(void);
    bool writeSlowFrameIfNeeded(void);
    void blackboxAdvanceIterationTimers(void);
    bool testBlackboxConditionUncached(flightLogFieldCondition_e condition);
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

gyroDev_t gyroDev;
static bool servosPresent = false; // returned by the hasServos() stub

static uint8_t serialCapture[256];
static size_t serialCaptureSize;

static uint32_t readUnsignedVB(size_t *offset)
{
    uint32_t value = 0;
    unsigned shift = 0;
    while (*offset < serialCaptureSize) {
        const uint8_t byte = serialCapture[(*offset)++];
        value |= (uint32_t)(byte & 0x7f) << shift;
        if ((byte & 0x80) == 0) {
            return value;
        }
        shift += 7;
    }
    ADD_FAILURE() << "truncated variable-byte value";
    return 0;
}

static int32_t readSignedVB(size_t *offset)
{
    const uint32_t encoded = readUnsignedVB(offset);
    return (int32_t)((encoded >> 1) ^ (uint32_t)-(int32_t)(encoded & 1));
}

TEST(BlackboxTest, TestInitIntervals)
{
    blackboxConfigMutable()->sample_rate = 4; // sample_rate = PID loop frequency / 16
    // 250Hz PIDloop
    targetPidLooptime = 4000;
    blackboxInit();
    EXPECT_EQ(8, blackboxIInterval);
    EXPECT_EQ(0, blackboxPInterval);
    EXPECT_EQ(2048, blackboxSInterval);

    // 500Hz PIDloop
    targetPidLooptime = 2000;
    blackboxInit();
    EXPECT_EQ(16, blackboxIInterval);
    EXPECT_EQ(16, blackboxPInterval);
    EXPECT_EQ(4096, blackboxSInterval);

    blackboxConfigMutable()->sample_rate = 1; // sample_rate = PID loop frequency / 2
    // 2kHz PIDloop
    targetPidLooptime = 500;
    blackboxInit();
    EXPECT_EQ(64, blackboxIInterval);
    EXPECT_EQ(2, blackboxPInterval);
    EXPECT_EQ(16384, blackboxSInterval);

    blackboxConfigMutable()->sample_rate = 2;
    // 4kHz PIDloop
    targetPidLooptime = 250;
    blackboxInit();
    EXPECT_EQ(128, blackboxIInterval);
    EXPECT_EQ(4, blackboxPInterval);
    EXPECT_EQ(32768, blackboxSInterval);

    blackboxConfigMutable()->sample_rate = 3;
    // 8kHz PIDloop
    targetPidLooptime = 125;
    blackboxInit();
    EXPECT_EQ(256, blackboxIInterval);
    EXPECT_EQ(8, blackboxPInterval);
    EXPECT_EQ(65536, blackboxSInterval);
}

TEST(BlackboxTest, Test_500Hz)
{
    blackboxConfigMutable()->sample_rate = 0;
    // 500Hz PIDloop
    targetPidLooptime = 2000;
    blackboxInit();
    EXPECT_TRUE(blackboxShouldLogIFrame());
    EXPECT_TRUE(blackboxShouldLogPFrame());
    for (int ii = 0; ii < 15; ++ii) {
        blackboxAdvanceIterationTimers();
        EXPECT_FALSE(blackboxShouldLogIFrame());
        EXPECT_TRUE(blackboxShouldLogPFrame());
    }
    blackboxAdvanceIterationTimers();
    EXPECT_TRUE(blackboxShouldLogIFrame());
    EXPECT_TRUE(blackboxShouldLogPFrame());
}

TEST(BlackboxTest, Test_1kHz)
{
    blackboxConfigMutable()->sample_rate = 0;
    // 1kHz PIDloop
    targetPidLooptime = 1000;
    blackboxInit();
    EXPECT_TRUE(blackboxShouldLogIFrame());
    EXPECT_TRUE(blackboxShouldLogPFrame());
    EXPECT_EQ(0, blackboxSlowFrameIterationTimer);
    EXPECT_FALSE(blackboxSlowFrameIterationTimer >= blackboxSInterval);
    blackboxSlowFrameIterationTimer = blackboxSInterval;
    EXPECT_TRUE(writeSlowFrameIfNeeded());
    EXPECT_EQ(0, blackboxSlowFrameIterationTimer);

    for (int ii = 0; ii < 31; ++ii) {
        blackboxAdvanceIterationTimers();
        EXPECT_FALSE(blackboxShouldLogIFrame());
        EXPECT_TRUE(blackboxShouldLogPFrame());
        EXPECT_EQ(ii + 1, blackboxSlowFrameIterationTimer);
        EXPECT_FALSE(writeSlowFrameIfNeeded());
    }
    blackboxAdvanceIterationTimers();
    EXPECT_TRUE(blackboxShouldLogIFrame());
    EXPECT_TRUE(blackboxShouldLogPFrame());
}

TEST(BlackboxTest, Test_2kHz)
{
    blackboxConfigMutable()->sample_rate = 1;
    // 2kHz PIDloop
    targetPidLooptime = 500;
    blackboxInit();
    EXPECT_EQ(64, blackboxIInterval);
    EXPECT_EQ(2, blackboxPInterval);
    EXPECT_TRUE(blackboxShouldLogIFrame());
    EXPECT_TRUE(blackboxShouldLogPFrame());
    blackboxAdvanceIterationTimers();
    EXPECT_FALSE(blackboxShouldLogIFrame());
    EXPECT_FALSE(blackboxShouldLogPFrame());

    for (int ii = 0; ii < 31; ++ii) {
        blackboxAdvanceIterationTimers();
        EXPECT_FALSE(blackboxShouldLogIFrame());
        EXPECT_TRUE(blackboxShouldLogPFrame());

        blackboxAdvanceIterationTimers();
        EXPECT_FALSE(blackboxShouldLogIFrame());
        EXPECT_FALSE(blackboxShouldLogPFrame());
    }

    blackboxAdvanceIterationTimers();
    EXPECT_TRUE(blackboxShouldLogIFrame());
    EXPECT_TRUE(blackboxShouldLogPFrame());

    blackboxAdvanceIterationTimers();
    EXPECT_FALSE(blackboxShouldLogIFrame());
    EXPECT_FALSE(blackboxShouldLogPFrame());
}

TEST(BlackboxTest, Test_8kHz)
{
    blackboxConfigMutable()->sample_rate = 3;
    // 8kHz PIDloop
    targetPidLooptime = 125;
    blackboxInit();
    EXPECT_TRUE(blackboxShouldLogIFrame());
    EXPECT_TRUE(blackboxShouldLogPFrame());
    EXPECT_EQ(0, blackboxSlowFrameIterationTimer);
    EXPECT_FALSE(blackboxSlowFrameIterationTimer >= blackboxSInterval);
    blackboxSlowFrameIterationTimer = blackboxSInterval;
    EXPECT_TRUE(writeSlowFrameIfNeeded());
    EXPECT_EQ(0, blackboxSlowFrameIterationTimer);

    for (int ii = 0; ii < 255; ++ii) {
        blackboxAdvanceIterationTimers();
        EXPECT_FALSE(blackboxShouldLogIFrame());
        EXPECT_EQ(ii + 1, blackboxSlowFrameIterationTimer);
        EXPECT_FALSE(writeSlowFrameIfNeeded());
    }
    blackboxAdvanceIterationTimers();
    EXPECT_TRUE(blackboxShouldLogIFrame());
    EXPECT_TRUE(blackboxShouldLogPFrame());
}

TEST(BlackboxTest, Test_zero_p_interval)
{
    blackboxConfigMutable()->sample_rate = 4;
    // 250Hz PIDloop
    targetPidLooptime = 4000;
    blackboxInit();
    EXPECT_EQ(8, blackboxIInterval);
    EXPECT_EQ(0, blackboxPInterval);
    EXPECT_TRUE(blackboxShouldLogIFrame());
    EXPECT_FALSE(blackboxShouldLogPFrame());

    for (int ii = 0; ii < 7; ++ii) {
        blackboxAdvanceIterationTimers();
        EXPECT_FALSE(blackboxShouldLogIFrame());
        EXPECT_FALSE(blackboxShouldLogPFrame());
    }
    blackboxAdvanceIterationTimers();
    EXPECT_TRUE(blackboxShouldLogIFrame());
    EXPECT_FALSE(blackboxShouldLogPFrame());

    // the I-frame-only state must be reportable without dividing by the zero P interval
    EXPECT_EQ(0, blackboxGetPRatio());
}

TEST(BlackboxTest, Test_sample_rate_out_of_range)
{
    // sample_rate arrives unvalidated over MSP and is indexed into the CMS rate table
    // with no bounds check, so an out of range value has to be clamped, not just shifted.
    // The CLI bounds checks the same value and reports it as corrupted instead.
    blackboxConfigMutable()->sample_rate = 255;
    // 1kHz PIDloop
    targetPidLooptime = 1000;
    blackboxInit();
    EXPECT_EQ(32, blackboxIInterval);
    EXPECT_EQ(BLACKBOX_SAMPLE_RATE_MAX, blackboxConfig()->sample_rate);
    EXPECT_EQ(16, blackboxPInterval);
}

TEST(BlackboxTest, Test_CalculatePDenom)
{
    blackboxConfigMutable()->sample_rate = 0;
    // note I-frame is logged every 32ms regardless of PIDloop rate

    // 1kHz PIDloop
    targetPidLooptime = 1000;
    blackboxInit();
    EXPECT_EQ(32, blackboxIInterval);
    EXPECT_EQ(32, blackboxCalculatePDenom(1, 1)); // 1kHz logging
    EXPECT_EQ(16, blackboxCalculatePDenom(1, 2));
    EXPECT_EQ(8, blackboxCalculatePDenom(1, 4));

    // 2kHz PIDloop
    targetPidLooptime = 500;
    blackboxInit();
    EXPECT_EQ(64, blackboxIInterval);
    EXPECT_EQ(64, blackboxCalculatePDenom(1, 1));
    EXPECT_EQ(32, blackboxCalculatePDenom(1, 2)); // 1kHz logging
    EXPECT_EQ(16, blackboxCalculatePDenom(1, 4));

    // 4kHz PIDloop
    targetPidLooptime = 250;
    blackboxInit();
    EXPECT_EQ(128, blackboxIInterval);
    EXPECT_EQ(128, blackboxCalculatePDenom(1, 1));
    EXPECT_EQ(64, blackboxCalculatePDenom(1, 2));
    EXPECT_EQ(32, blackboxCalculatePDenom(1, 4)); // 1kHz logging
    EXPECT_EQ(16, blackboxCalculatePDenom(1, 8));

    // 8kHz PIDloop
    targetPidLooptime = 125;
    blackboxInit();
    EXPECT_EQ(256, blackboxIInterval);
    EXPECT_EQ(256, blackboxCalculatePDenom(1, 1));
    EXPECT_EQ(128, blackboxCalculatePDenom(1, 2));
    EXPECT_EQ(64, blackboxCalculatePDenom(1, 4));
    EXPECT_EQ(32, blackboxCalculatePDenom(1, 8)); // 1kHz logging
    EXPECT_EQ(16, blackboxCalculatePDenom(1, 16));
}

TEST(BlackboxTest, Test_CalculatePDenom_zero_rate)
{
    blackboxConfigMutable()->sample_rate = 0;
    // 1kHz PIDloop
    targetPidLooptime = 1000;
    blackboxInit();
    EXPECT_EQ(32, blackboxIInterval);

    // a legacy MSP_SET_BLACKBOX_CONFIG payload carries rate_num and rate_denom unvalidated
    EXPECT_EQ(0, blackboxCalculatePDenom(1, 0));
    EXPECT_EQ(0, blackboxCalculatePDenom(0, 0));
    // rate_num of 0 was the legacy way of asking for I frames only
    EXPECT_EQ(0, blackboxCalculatePDenom(0, 1));
}

TEST(BlackboxTest, Test_CalculateSampleRate_zero_p_ratio)
{
    // 1kHz PIDloop
    targetPidLooptime = 1000;
    // p_ratio of 0 was the legacy sentinel for logging I frames only
    EXPECT_EQ(4, blackboxCalculateSampleRate(0));
    // and the result always has to stay a selectable blackbox_sample_rate
    EXPECT_LE(blackboxCalculateSampleRate(1), 4);

    // 8kHz PIDloop, where the unclamped result would be llog2(256) = 8
    targetPidLooptime = 125;
    EXPECT_EQ(4, blackboxCalculateSampleRate(0));
    EXPECT_LE(blackboxCalculateSampleRate(1), 4);
}

TEST(BlackboxTest, Test_CalculateRates)
{
    // 1kHz PIDloop
    targetPidLooptime = 1000;
    blackboxConfigMutable()->sample_rate = 0;
    blackboxInit();
    EXPECT_EQ(32, blackboxIInterval);
    EXPECT_EQ(1, blackboxPInterval);
    EXPECT_EQ(1, blackboxGetRateDenom());

    blackboxConfigMutable()->sample_rate = 1;
    blackboxInit();
    EXPECT_EQ(32, blackboxIInterval);
    EXPECT_EQ(2, blackboxPInterval);
    EXPECT_EQ(2, blackboxGetRateDenom());

    blackboxConfigMutable()->sample_rate = 2;
    blackboxInit();
    EXPECT_EQ(32, blackboxIInterval);
    EXPECT_EQ(4, blackboxPInterval);
    EXPECT_EQ(4, blackboxGetRateDenom());


    // 8kHz PIDloop
    targetPidLooptime = 125;
    blackboxConfigMutable()->sample_rate = 3; // 1kHz logging
    blackboxInit();
    EXPECT_EQ(256, blackboxIInterval);
    EXPECT_EQ(8, blackboxPInterval);
    EXPECT_EQ(8, blackboxGetRateDenom());

    blackboxConfigMutable()->sample_rate = 4; // 500Hz logging
    blackboxInit();
    EXPECT_EQ(256, blackboxIInterval);
    EXPECT_EQ(16, blackboxPInterval);
    EXPECT_EQ(16, blackboxGetRateDenom());

    blackboxConfigMutable()->sample_rate = 2; // 2kHz logging
    blackboxInit();
    EXPECT_EQ(256, blackboxIInterval);
    EXPECT_EQ(4, blackboxPInterval);
    EXPECT_EQ(4, blackboxGetRateDenom());

    blackboxConfigMutable()->sample_rate = 1; // 4kHz logging
    blackboxInit();
    EXPECT_EQ(256, blackboxIInterval);
    EXPECT_EQ(2, blackboxPInterval);
    EXPECT_EQ(2, blackboxGetRateDenom());

    blackboxConfigMutable()->sample_rate = 0; // 8kHz logging
    blackboxInit();
    EXPECT_EQ(256, blackboxIInterval);
    EXPECT_EQ(1, blackboxPInterval);
    EXPECT_EQ(1, blackboxGetRateDenom());

    // 0.126 PIDloop = 7.94kHz
    targetPidLooptime = 126;
    blackboxConfigMutable()->sample_rate = 3; // 0.992kHz logging
    blackboxInit();
    EXPECT_EQ(253, blackboxIInterval);
    EXPECT_EQ(8, blackboxPInterval);
    EXPECT_EQ(8, blackboxGetRateDenom());

}

#ifdef USE_ADRC
TEST(BlackboxTest, AdrcFieldSchemaAndConditionAreExact)
{
    struct expectedField_s {
        const char *name;
        int8_t fieldNameIndex;
        uint8_t isSigned;
        uint8_t Iencode;
    };
    static const expectedField_s expected[] = {
        {"adrcPidSum", 0, FLIGHT_LOG_FIELD_SIGNED, FLIGHT_LOG_FIELD_ENCODING_SIGNED_VB},
        {"adrcPidSum", 1, FLIGHT_LOG_FIELD_SIGNED, FLIGHT_LOG_FIELD_ENCODING_SIGNED_VB},
        {"adrcPidSum", 2, FLIGHT_LOG_FIELD_SIGNED, FLIGHT_LOG_FIELD_ENCODING_SIGNED_VB},
        {"adrcCommandedCollective", -1, FLIGHT_LOG_FIELD_UNSIGNED, FLIGHT_LOG_FIELD_ENCODING_UNSIGNED_VB},
        {"adrcAppliedCollective", -1, FLIGHT_LOG_FIELD_UNSIGNED, FLIGHT_LOG_FIELD_ENCODING_UNSIGNED_VB},
        {"adrcState", -1, FLIGHT_LOG_FIELD_UNSIGNED, FLIGHT_LOG_FIELD_ENCODING_UNSIGNED_VB},
        {"adrcGateResetCount", -1, FLIGHT_LOG_FIELD_UNSIGNED, FLIGHT_LOG_FIELD_ENCODING_UNSIGNED_VB},
    };

    ASSERT_EQ((int)ARRAYLEN(expected), blackboxGetAdrcFieldCountForTest());
    for (unsigned i = 0; i < ARRAYLEN(expected); i++) {
        blackboxAdrcFieldDefinitionTest_t actual;
        ASSERT_TRUE(blackboxGetAdrcFieldDefinitionForTest(i, &actual));
        EXPECT_STREQ(expected[i].name, actual.name);
        EXPECT_EQ(expected[i].fieldNameIndex, actual.fieldNameIndex);
        EXPECT_EQ(expected[i].isSigned, actual.isSigned);
        EXPECT_EQ(FLIGHT_LOG_FIELD_PREDICTOR_0, actual.Ipredict);
        EXPECT_EQ(expected[i].Iencode, actual.Iencode);
        EXPECT_EQ(FLIGHT_LOG_FIELD_PREDICTOR_PREVIOUS, actual.Ppredict);
        EXPECT_EQ(FLIGHT_LOG_FIELD_ENCODING_SIGNED_VB, actual.Pencode);
    }
    blackboxAdrcFieldDefinitionTest_t unused;
    EXPECT_FALSE(blackboxGetAdrcFieldDefinitionForTest(ARRAYLEN(expected), &unused));

    *currentPidProfile = {};
    blackboxConfigMutable()->fields_disabled_mask = 0;
    currentPidProfile->pid_type = PID_TYPE_ADRC;
    debugMode = DEBUG_ADRC;
    EXPECT_TRUE(blackboxAdrcDebugConditionForTest());

    currentPidProfile->pid_type = PID_TYPE_CLASSIC;
    EXPECT_FALSE(blackboxAdrcDebugConditionForTest());
    currentPidProfile->pid_type = PID_TYPE_ADRC;
    debugMode = DEBUG_NONE;
    EXPECT_FALSE(blackboxAdrcDebugConditionForTest());
    debugMode = DEBUG_ADRC;
    blackboxConfigMutable()->fields_disabled_mask = 1u << FLIGHT_LOG_FIELD_SELECT_DEBUG_LOG;
    EXPECT_FALSE(blackboxAdrcDebugConditionForTest());

    blackboxConfigMutable()->fields_disabled_mask = 0;
    debugMode = DEBUG_NONE;
    currentPidProfile->pid_type = PID_TYPE_CLASSIC;
}

TEST(BlackboxTest, AdrcInactiveFieldsDoNotReuseHistory)
{
    blackboxConfigMutable()->device = BLACKBOX_DEVICE_SERIAL;
    *currentPidProfile = {};
    const blackboxAdrcTestState_t stale = {{10, -20, 30}, 400, 350, 101, 12};
    // First verify that an active ADRC frame replaces stale data with live values.
    pidRuntime = {};
    pidData[0].Sum = 1.25f;
    pidData[1].Sum = -2.5f;
    pidData[2].Sum = 3.0f;
    pidRuntime.adrc.observedCommandedCollective = 0.4f;
    pidRuntime.adrc.observedAppliedCollective = 0.35f;
    pidRuntime.adrc.gateResetCount = 7;
    currentPidProfile->pid_type = PID_TYPE_ADRC;
    debugMode = DEBUG_ADRC;
    serialCaptureSize = 0;
    blackboxLoadAndWriteAdrcStateForTest(&stale);
    size_t activeOffset = 0;
    EXPECT_EQ(12, readSignedVB(&activeOffset));
    EXPECT_EQ(-25, readSignedVB(&activeOffset));
    EXPECT_EQ(30, readSignedVB(&activeOffset));
    EXPECT_EQ(400u, readUnsignedVB(&activeOffset));
    EXPECT_EQ(350u, readUnsignedVB(&activeOffset));
    EXPECT_EQ(0u, readUnsignedVB(&activeOffset));
    EXPECT_EQ(7u, readUnsignedVB(&activeOffset));
    EXPECT_EQ(serialCaptureSize, activeOffset);
    for (int scenario = 0; scenario < 2; ++scenario) {
        currentPidProfile->pid_type = scenario ? PID_TYPE_ADRC : PID_TYPE_CLASSIC;
        debugMode = scenario ? DEBUG_NONE : DEBUG_ADRC;
        serialCaptureSize = 0;
        blackboxLoadAndWriteAdrcStateForTest(&stale);
        size_t offset = 0;
        for (int i = 0; i < 3; ++i) {
            EXPECT_EQ(0, readSignedVB(&offset));
        }
        for (int i = 0; i < 4; ++i) {
            EXPECT_EQ(0u, readUnsignedVB(&offset));
        }
        EXPECT_EQ(serialCaptureSize, offset);
    }
    currentPidProfile->pid_type = PID_TYPE_CLASSIC;
    debugMode = DEBUG_NONE;
    blackboxConfigMutable()->device = BLACKBOX_DEVICE_NONE;
}

TEST(BlackboxTest, AdrcWireEncodingMatchesFieldOrder)
{
    blackboxConfigMutable()->device = BLACKBOX_DEVICE_SERIAL;
    const blackboxAdrcTestState_t intraframe = {
        .pidSum = {-10, 0, 300},
        .commandedCollective = 250,
        .appliedCollective = 875,
        .state = 101,
        .gateResetCount = 123456,
    };

    serialCaptureSize = 0;
    blackboxWriteAdrcIntraframeForTest(&intraframe);
    size_t offset = 0;
    EXPECT_EQ(-10, readSignedVB(&offset));
    EXPECT_EQ(0, readSignedVB(&offset));
    EXPECT_EQ(300, readSignedVB(&offset));
    EXPECT_EQ(250u, readUnsignedVB(&offset));
    EXPECT_EQ(875u, readUnsignedVB(&offset));
    EXPECT_EQ(101u, readUnsignedVB(&offset));
    EXPECT_EQ(123456u, readUnsignedVB(&offset));
    EXPECT_EQ(serialCaptureSize, offset);

    const blackboxAdrcTestState_t previous = {
        .pidSum = {-20, 50, 250},
        .commandedCollective = 300,
        .appliedCollective = 800,
        .state = 97,
        .gateResetCount = 123450,
    };
    serialCaptureSize = 0;
    blackboxWriteAdrcInterframeForTest(&intraframe, &previous);
    offset = 0;
    EXPECT_EQ(10, readSignedVB(&offset));
    EXPECT_EQ(-50, readSignedVB(&offset));
    EXPECT_EQ(50, readSignedVB(&offset));
    EXPECT_EQ(-50, readSignedVB(&offset));
    EXPECT_EQ(75, readSignedVB(&offset));
    EXPECT_EQ(4, readSignedVB(&offset));
    EXPECT_EQ(6, readSignedVB(&offset));
    EXPECT_EQ(serialCaptureSize, offset);
    blackboxConfigMutable()->device = BLACKBOX_DEVICE_NONE;
}
#endif

TEST(BlackboxTest, Test_servo_field_disable)
{
    // CONDITION(SERVOS) used to test the bare FIELD_SELECT(SERVO) constant instead of
    // isFieldEnabled(), so blackbox_disable_servos could never take the servo fields out of the log
    servosPresent = true;
    blackboxConfigMutable()->fields_disabled_mask = 0;
    EXPECT_TRUE(testBlackboxConditionUncached(FLIGHT_LOG_FIELD_CONDITION_SERVOS));

    blackboxConfigMutable()->fields_disabled_mask = 1 << FLIGHT_LOG_FIELD_SELECT_SERVO;
    EXPECT_FALSE(testBlackboxConditionUncached(FLIGHT_LOG_FIELD_CONDITION_SERVOS));

    // an enabled field still needs a servo mixer before anything is logged
    servosPresent = false;
    blackboxConfigMutable()->fields_disabled_mask = 0;
    EXPECT_FALSE(testBlackboxConditionUncached(FLIGHT_LOG_FIELD_CONDITION_SERVOS));
}


// STUBS
extern "C" {
float mixerGetAdrcThrottle(void) { return 0; }
float mixerGetAdrcCommandedThrottle(void) { return 0; }
pidRuntime_t pidRuntime;

PG_REGISTER(flight3DConfig_t, flight3DConfig, PG_MOTOR_3D_CONFIG, 0);
PG_REGISTER(mixerConfig_t, mixerConfig, PG_MIXER_CONFIG, 0);
PG_REGISTER(motorConfig_t, motorConfig, PG_MOTOR_CONFIG, 0);
PG_REGISTER(batteryConfig_t, batteryConfig, PG_BATTERY_CONFIG, 0);
PG_REGISTER(rxConfig_t, rxConfig, PG_RX_CONFIG, 0);
PG_REGISTER_ARRAY(modeActivationCondition_t, MAX_MODE_ACTIVATION_CONDITION_COUNT, modeActivationConditions, PG_MODE_ACTIVATION_PROFILE, 0);
PG_REGISTER(accelerometerConfig_t, accelerometerConfig, PG_ACCELEROMETER_CONFIG, 0);
PG_REGISTER(armingConfig_t, armingConfig, PG_ARMING_CONFIG, 0);
PG_REGISTER(autopilotConfig_t, autopilotConfig, PG_AUTOPILOT, 0);
PG_REGISTER(barometerConfig_t, barometerConfig, PG_BAROMETER_CONFIG, 0);
PG_REGISTER(compassConfig_t, compassConfig, PG_COMPASS_CONFIG, 0);
PG_REGISTER_ARRAY(controlRateConfig_t, CONTROL_RATE_PROFILE_COUNT, controlRateProfiles, PG_CONTROL_RATE_PROFILES, 0);
PG_REGISTER(currentSensorADCConfig_t, currentSensorADCConfig, PG_CURRENT_SENSOR_ADC_CONFIG, 0);
PG_REGISTER(featureConfig_t, featureConfig, PG_FEATURE_CONFIG, 0);
PG_REGISTER(gyroConfig_t, gyroConfig, PG_GYRO_CONFIG, 0);
PG_REGISTER(pilotConfig_t, pilotConfig, PG_PILOT_CONFIG, 0);
PG_REGISTER(positionConfig_t, positionConfig, PG_POSITION, 0);
PG_REGISTER(rcControlsConfig_t, rcControlsConfig, PG_RC_CONTROLS_CONFIG, 0);
PG_REGISTER(systemConfig_t, systemConfig, PG_SYSTEM_CONFIG, 0);
PG_REGISTER_ARRAY(voltageSensorADCConfig_t, MAX_VOLTAGE_SENSOR_ADC, voltageSensorADCConfig, PG_VOLTAGE_SENSOR_ADC_CONFIG, 0);

const char * const targetName = "UNITTEST";
const char * const shortGitRevision = "";
const char * const buildDate = "Jan 01 1970";
const char * const buildTime = "00:00:00";
const char * const debugModeNames[DEBUG_COUNT] = { "NONE" };
const char * const lookupTableMixerType[] = { "" };

acc_t acc;
baro_t baro;
mag_t mag;
quaternion_t imuAttitudeQuaternion;
static batteryProfile_t testBatteryProfile;
const batteryProfile_t *currentBatteryProfile = &testBatteryProfile;
uint8_t activePidLoopDenom = 1;
float rcCommand[4];
float motor[MAX_SUPPORTED_MOTORS];
int16_t servo[MAX_SUPPORTED_SERVOS];
pidAxisData_t pidData[3];

int32_t getAmperageLatest(void) { return 0; }
uint16_t getRssi(void) { return 0; }
float mixerGetThrottle(void) { return 0.0f; }
float pidGetPreviousSetpoint(int) { return 0.0f; }

uint8_t armingFlags;
uint8_t stateFlags;
const uint32_t baudRates[] = {0, 9600, 19200, 38400, 57600, 115200, 230400, 250000,
        400000, 460800, 500000, 921600, 1000000, 1500000, 2000000, 2470000}; // see baudRate_e
uint8_t debugMode = 0;
int16_t debug[DEBUG16_VALUE_COUNT];
extern int32_t blackboxHeaderBudget;
gpsSolutionData_t gpsSol;
gpsLocation_t GPS_home_llh;

uint32_t gpsDateTimeToEpoch(const gpsDateTime_t *) { return 0; }

gyro_t gyro;

float motor_disarmed[MAX_SUPPORTED_MOTORS];
static pidProfile_t testPidProfile;
pidProfile_t *currentPidProfile = &testPidProfile;
uint32_t targetPidLooptime;

boxBitmask_t rcModeActivationMask;

void mspSerialAllocatePorts(void) {}
uint32_t getArmingBeepTimeMicros(void) {return 0;}
uint16_t getBatteryVoltageLatest(void) {return 0;}
bool hasServos(void) { return servosPresent; }
uint8_t getMotorCount(void) {return 4;}
bool areMotorsRunning(void) { return false; }
bool IS_RC_MODE_ACTIVE(boxId_e) {return false;}
bool isModeActivationConditionPresent(boxId_e) {return false;}
uint32_t millis(void) {return 0;}
bool sensors(uint32_t) {return false;}
void serialWrite(serialPort_t *, uint8_t value)
{
    if (serialCaptureSize < ARRAYLEN(serialCapture)) {
        serialCapture[serialCaptureSize++] = value;
    }
}
uint32_t serialTxBytesFree(const serialPort_t *) {return ARRAYLEN(serialCapture) - serialCaptureSize;}
bool isSerialTransmitBufferEmpty(const serialPort_t *) {return false;}
bool featureIsEnabled(uint32_t) {return false;}
void mspSerialReleasePortIfAllocated(serialPort_t *) {}
serialPort_t *findSharedSerialPort(uint16_t , serialPortFunction_e ) {return NULL;}
serialPort_t *openSerialPort(serialPortIdentifier_e, serialPortFunction_e, serialReceiveCallbackPtr, void *, uint32_t, portMode_e, portOptions_e) {return NULL;}
void closeSerialPort(serialPort_t *) {}
portSharing_e determinePortSharing(serialPortIdentifier_e, serialPortFunction_e ) {return PORTSHARING_UNUSED;}
failsafePhase_e failsafePhase(void) {return FAILSAFE_IDLE;}
bool rxAreFlightChannelsValid(void) {return false;}
bool isRxReceivingSignal(void) {return false;}
bool isRssiConfigured(void) {return false;}
float getMotorOutputLow(void) {return 0.0;}
float getMotorOutputHigh(void) {return 0.0;}
}
