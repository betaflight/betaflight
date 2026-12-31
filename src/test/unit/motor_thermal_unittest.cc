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

#include <math.h>
#include <stdint.h>
#include <string.h>

extern "C" {
#include "platform.h"

#include "build/debug.h"
#include "config/feature.h"
#include "drivers/dshot.h"
#include "drivers/dshot_command.h"
#include "drivers/motor.h"
#include "fc/rc_controls.h"
#include "fc/runtime_config.h"
#include "flight/mixer.h"
#include "flight/motor_noise.h"
#include "flight/motor_thermal.h"
#include "io/gps.h"
#include "pg/motor.h"
#include "pg/motor_thermal.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "sensors/barometer.h"
#include "sensors/sensors.h"

PG_REGISTER(motorConfig_t, motorConfig, PG_MOTOR_CONFIG, 0);
PG_REGISTER(flight3DConfig_t, flight3DConfig, PG_MOTOR_3D_CONFIG, 0);

uint8_t debugMode;
int16_t debug[DEBUG16_VALUE_COUNT];
uint8_t armingFlags;
uint8_t stateFlags;
gpsSolutionData_t gpsSol;
baro_t baro;
dshotTelemetryState_t dshotTelemetryState;
float motor[MAX_SUPPORTED_MOTORS];

static bool is3D, isNullDevice, isTelemetryActive;
static bool areMotorsIdle = true, isQueueEmpty = true;
static int edtRequests;
static int gyroTemp;
static int vbatCentivolts, centiAmps;
static float motorRpm[MAX_SUPPORTED_MOTORS];

bool featureIsEnabled(const uint32_t mask) { return is3D && mask == FEATURE_3D; }
bool isMotorProtocolDshot(void) { return false; }

// Same shape as DShot: 1000 internal units are full duty in 3D, 2000 are full duty otherwise
float motorConvertFromExternal(uint16_t external)
{
    return isNullDevice ? 0.0f : (external - 1000) * 2.0f;
}

uint16_t motorConvertToExternal(float value)
{
    return isNullDevice ? 0 : lrintf(1000.0f + value * 0.5f);
}

uint8_t getMotorCount(void) { return 4; }
uint16_t getBatteryVoltage(void) { return vbatCentivolts; }
int32_t getAmperage(void) { return centiAmps; }
float motorEstimateMaxRpm(void) { return 0.8f * 0.01f * vbatCentivolts * motorConfig()->kv; }
bool isDshotTelemetryActive(void) { return isTelemetryActive; }
float getDshotRpm(uint8_t motorIndex) { return motorRpm[motorIndex]; }
bool dshotCommandQueueEmpty(void) { return isQueueEmpty; }
bool motorIsMotorIdle(unsigned) { return areMotorsIdle; }
void dshotCommandWrite(uint8_t, uint8_t, uint8_t command, dshotCommandType_e)
{
    edtRequests += command == DSHOT_CMD_EXTENDED_TELEMETRY_ENABLE;
}
int16_t gyroReadTemperature(void) { return gyroTemp; }
int16_t gyroGetTemperature(void) { return gyroTemp; }
bool sensors(uint32_t) { return false; }
bool isAltitudeAvailable(void) { return false; }
float getAltitudeDerivative(void) { return 0.0f; }
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

#define PID_HZ 8000

static timeUs_t nowUs = 1000000;

static void setCommand(float external)
{
    for (int i = 0; i < 4; i++) {
        motor[i] = motorConvertFromExternal(external);
    }
}

static void runModel(float seconds, timeUs_t stepUs = 10000)
{
    for (int n = lrintf(seconds * 1e6f / stepUs); n > 0; n--) {
        nowUs += stepUs;
        motorThermalUpdate(nowUs);
    }
}

// A sine on the motor command, amplitude in internal motor units
static void runNoise(float freqHz, float amplitude, float seconds = 4.0f)
{
    float out[4];
    for (int n = 0; n < lrintf(seconds * PID_HZ); n++) {
        const float value = motorConvertFromExternal(1700) + amplitude * sinf(2.0f * M_PIf * fmodf(freqHz * n / PID_HZ, 1.0f));
        for (int i = 0; i < 4; i++) {
            out[i] = value;
        }
        motorNoiseUpdate(out, 4);
    }
}

static void resetModel(void)
{
    is3D = isNullDevice = isTelemetryActive = false;
    gyroTemp = 20;
    vbatCentivolts = 1600;
    centiAmps = 0;
    pgResetAll();
    motorConfigMutable()->kv = 2800;
    motorConfigMutable()->motorPoleCount = 14;
    motorThermalConfigMutable()->stator_height_dmm = 35;
    flight3DConfigMutable()->neutral3d = 1500;
    DISABLE_ARMING_FLAG(ARMED);
    setCommand(1000);
    motorNoiseInit(1.0f / PID_HZ);
    motorThermalInit();
}

TEST(MotorNoiseUnittest, MeasuresTheBand)
{
    resetModel();
    runNoise(100, 0);
    EXPECT_NEAR(0.0f, motorNoiseRms(0), 1e-3f);

    // 100 internal units are 50 external units, 5 % of full duty
    runNoise(100, 100);
    EXPECT_NEAR(50.0f / sqrtf(2.0f), motorNoiseRms(0), 2.0f);

    // the prop follows the command below the band
    motorNoiseInit(1.0f / PID_HZ);
    runNoise(3, 100);
    EXPECT_LT(motorNoiseRms(0), 8.0f);
}

TEST(MotorNoiseUnittest, UsesTheDutyOfOneDirectionIn3D)
{
    resetModel();
    is3D = true;
    motorNoiseInit(1.0f / PID_HZ);
    runNoise(100, 50);      // 5 % of the 1000 internal units of one direction
    EXPECT_NEAR(50.0f / sqrtf(2.0f), motorNoiseRms(0), 2.0f);
}

TEST(MotorNoiseUnittest, StaysFiniteWithoutMotorDevice)
{
    resetModel();
    isNullDevice = true;
    motorNoiseInit(1.0f / PID_HZ);
    runNoise(100, 100, 0.1f);
    EXPECT_EQ(0.0f, motorNoiseRms(0));
    runModel(1);
    EXPECT_TRUE(isfinite(motorThermalGetMaxTemp()));
}

// Runs before the tests that arm: the ambient is frozen at the first arm
TEST(MotorThermalUnittest, TakesTheAmbientFromAColdEscBeforeArming)
{
    resetModel();
    isTelemetryActive = true;
    runModel(5);
    EXPECT_NEAR(20.0f, motorThermalGetMaxTemp(), 0.1f);
    EXPECT_EQ(0, edtRequests);                      // dshot_edt is off

    motorConfigMutable()->dev.useDshotEdt = true;
    areMotorsIdle = false;
    runModel(5);
    EXPECT_EQ(0, edtRequests);                      // not while a motor turns
    areMotorsIdle = true;
    isQueueEmpty = false;
    runModel(5);
    EXPECT_EQ(0, edtRequests);                      // not while another command is in the queue
    isQueueEmpty = true;
    runModel(3);
    EXPECT_EQ(3, edtRequests);

    for (int i = 0; i < 4; i++) {
        dshotTelemetryState.motorState[i].telemetryTypes = 1 << DSHOT_TELEMETRY_TYPE_TEMPERATURE;
        dshotTelemetryState.motorState[i].telemetryData[DSHOT_TELEMETRY_TYPE_TEMPERATURE] = 12;
    }
    runModel(5);
    EXPECT_EQ(3, edtRequests);                      // the ESCs answered
    EXPECT_NEAR(12.0f, motorThermalGetMaxTemp(), 0.1f);

    // the core clears the telemetry at arming: no request from here on, the ambient is frozen
    ENABLE_ARMING_FLAG(ARMED);
    for (int i = 0; i < 4; i++) {
        dshotTelemetryState.motorState[i].telemetryTypes = 0;
    }
    runModel(5);
    EXPECT_EQ(3, edtRequests);
    for (int i = 0; i < 4; i++) {
        dshotTelemetryState.motorState[i].telemetryTypes = 1 << DSHOT_TELEMETRY_TYPE_TEMPERATURE;
        dshotTelemetryState.motorState[i].telemetryData[DSHOT_TELEMETRY_TYPE_TEMPERATURE] = 2;
    }
    runModel(5);
    EXPECT_NEAR(12.0f, motorThermalGetMaxTemp(), 0.1f);
    memset(&dshotTelemetryState, 0, sizeof(dshotTelemetryState));
}

TEST(MotorThermalUnittest, RippleHeatGrowsWithTheSquareOfTheNoise)
{
    resetModel();
    const float ambient = motorThermalGetMaxTemp();
    runNoise(100, 100);
    runModel(3000);
    const float rise = motorThermalGetTemp(0) - ambient;
    EXPECT_GT(rise, 1.0f);

    resetModel();
    runNoise(100, 200);
    runModel(3000);
    EXPECT_NEAR(4.0f, (motorThermalGetTemp(0) - ambient) / rise, 0.05f);
}

TEST(MotorThermalUnittest, StaysAtAmbientWithoutBattery)
{
    resetModel();
    const float ambient = motorThermalGetMaxTemp();
    vbatCentivolts = 0;
    ENABLE_ARMING_FLAG(ARMED);
    setCommand(1500);
    runNoise(100, 200);
    runModel(60);
    EXPECT_NEAR(ambient, motorThermalGetMaxTemp(), 0.1f);
}

TEST(MotorThermalUnittest, IsStableOnTheSmallestMotorAtTheLongestStep)
{
    resetModel();
    const float ambient = motorThermalGetMaxTemp();
    motorConfigMutable()->kv = 40000;
    motorThermalConfigMutable()->stator_diameter_mm = MOTOR_STATOR_DIAMETER_MIN;
    motorThermalConfigMutable()->stator_height_dmm = MOTOR_STATOR_HEIGHT_MIN;
    motorThermalConfigMutable()->prop_diameter_dinch = MOTOR_PROP_DIAMETER_MAX;
    motorThermalInit();
    isTelemetryActive = true;
    for (int i = 0; i < 4; i++) {
        motorRpm[i] = 200000;       // the prop wash cooling is at its limit
    }
    ENABLE_ARMING_FLAG(ARMED);
    setCommand(1500);
    centiAmps = 4000;
    float previous = ambient;
    for (int n = 0; n < 200; n++) {
        runModel(0.2f, 200000);     // late task: the step is limited
        const float t = motorThermalGetTemp(0);
        ASSERT_TRUE(isfinite(t));
        ASSERT_GE(t, previous - 0.01f);     // no oscillation while it warms up
        previous = t;
    }
}

TEST(MotorThermalUnittest, SplitsTheBatteryCurrent)
{
    // without telemetry the motor with the larger command takes more
    resetModel();
    ENABLE_ARMING_FLAG(ARMED);
    centiAmps = 4000;
    setCommand(1400);
    motor[2] = motorConvertFromExternal(1700);
    runModel(20);
    EXPECT_GT(motorThermalGetTemp(2), motorThermalGetTemp(0) + 1.0f);
    EXPECT_NEAR(motorThermalGetTemp(0), motorThermalGetTemp(1), 1e-3f);

    // with telemetry a stalled motor gets the current that the props do not explain
    resetModel();
    ENABLE_ARMING_FLAG(ARMED);
    isTelemetryActive = true;
    setCommand(1500);
    for (int i = 0; i < 4; i++) {
        motorRpm[i] = 15000;
    }
    centiAmps = 2000;
    runModel(20);
    EXPECT_NEAR(motorThermalGetTemp(0), motorThermalGetTemp(3), 1e-3f);
    motorRpm[3] = 0;
    runModel(10);
    EXPECT_GT(motorThermalGetTemp(3), motorThermalGetTemp(0) + 10.0f);
}

TEST(MotorThermalUnittest, HeatsInADisarmedMotorTest)
{
    // the load current heats on top of the iron loss
    float temp[2];
    for (int i = 0; i < 2; i++) {
        resetModel();
        runModel(10);
        setCommand(1500);
        centiAmps = i ? 3000 : 0;
        runModel(20);
        temp[i] = motorThermalGetMaxTemp();
    }
    EXPECT_GT(temp[1], temp[0] + 1.0f);
}

TEST(MotorThermalUnittest, TakesTheCommandFromTheNeutralIn3D)
{
    // forward and reverse at the same distance from the neutral heat the same, a motor at the neutral does not
    resetModel();
    is3D = true;
    ENABLE_ARMING_FLAG(ARMED);
    centiAmps = 3000;
    setCommand(1500);
    motor[0] = motorConvertFromExternal(1700);
    motor[1] = motorConvertFromExternal(1300);
    runModel(20);
    EXPECT_NEAR(motorThermalGetTemp(0), motorThermalGetTemp(1), 1e-3f);
    EXPECT_GT(motorThermalGetTemp(0), motorThermalGetTemp(2) + 1.0f);
}

TEST(MotorThermalUnittest, WarnsAtTheThreshold)
{
    resetModel();
    EXPECT_FALSE(motorThermalWarning());            // off by default
    motorThermalConfigMutable()->warning_c = 100;
    EXPECT_FALSE(motorThermalWarning());
    ENABLE_ARMING_FLAG(ARMED);
    setCommand(1500);
    centiAmps = 10000;
    runModel(60);
    EXPECT_GE(motorThermalGetMaxTemp(), 100.0f);
    EXPECT_TRUE(motorThermalWarning());
}
