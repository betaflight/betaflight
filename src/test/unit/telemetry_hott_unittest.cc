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

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <limits.h>

extern "C" {
    #include "platform.h"

    #include "build/debug.h"

    #include "common/axis.h"
    #include "common/gps_conversion.h"

    #include "pg/pg.h"
    #include "pg/pg_ids.h"

    #include "drivers/system.h"
    #include "drivers/serial.h"
    #include "drivers/system.h"

    #include "fc/runtime_config.h"

    #include "flight/pid.h"

    #include "io/gps.h"
    #include "io/serial.h"

    #include "scheduler/scheduler.h"

    #include "sensors/barometer.h"
    #include "sensors/battery.h"
    #include "sensors/sensors.h"

    #include "telemetry/telemetry.h"
    #include "telemetry/hott.h"

    PG_REGISTER(telemetryConfig_t, telemetryConfig, PG_TELEMETRY_CONFIG, 0);
    PG_REGISTER(gpsConfig_t, gpsConfig, PG_GPS_CONFIG, 0);

    uint16_t testBatteryVoltage = 0;
    int32_t testAmperage = 0;
    int32_t testMAhDrawn = 0;

}

#include "unittest_macros.h"
#include "gtest/gtest.h"

extern "C" {
    void addGPSCoordinates(HOTT_GPS_MSG_t *hottGPSMessage, int32_t latitude, int32_t longitude);
    void hottEncodeClimbrate(int32_t vario, uint8_t *climbrateL, uint8_t *climbrateH, uint8_t *climbrate3s);
    extern int16_t testVario;
    extern timeDelta_t testTelemetryTaskPeriodUs;
    extern serialPortIdentifier_e testTelemetryProviderPort;
    extern bool testTelemetryEnabled;
}
// See http://en.wikipedia.org/wiki/Geographic_coordinate_conversion

HOTT_GPS_MSG_t hottGPSMessage;

HOTT_GPS_MSG_t *getGPSMessageForTest(void)
{
    memset(&hottGPSMessage, 0, sizeof(hottGPSMessage));
    return &hottGPSMessage;
}

TEST(TelemetryHottTest, UpdateGPSCoordinates1)
{
    // given
    HOTT_GPS_MSG_t *hottGPSMessage = getGPSMessageForTest();

    // Mayrhofen, Austria
    uint32_t longitude = GPS_coord_to_degrees("4710.5186");
    uint32_t latitude = GPS_coord_to_degrees("1151.4252");

    // when
    addGPSCoordinates(hottGPSMessage, latitude, longitude);

    // then
    EXPECT_EQ(hottGPSMessage->pos_NS, 0);
    EXPECT_EQ(hottGPSMessage->pos_NS_dm_H << 8 | hottGPSMessage->pos_NS_dm_L, 1151);
    EXPECT_EQ((int16_t)(hottGPSMessage->pos_NS_sec_H << 8 | hottGPSMessage->pos_NS_sec_L), 4251);

    EXPECT_EQ(hottGPSMessage->pos_EW, 0);
    EXPECT_EQ(hottGPSMessage->pos_EW_dm_H << 8 | hottGPSMessage->pos_EW_dm_L, 4710);
    EXPECT_EQ((int16_t)(hottGPSMessage->pos_EW_sec_H << 8 | hottGPSMessage->pos_EW_sec_L), 5186);
}

TEST(TelemetryHottTest, UpdateGPSCoordinates2)
{
    // given
    HOTT_GPS_MSG_t *hottGPSMessage = getGPSMessageForTest();

    // Hampstead Heath, London
    // 51.563886, -0.159960
    uint32_t longitude = GPS_coord_to_degrees("5156.3886");
    uint32_t latitude  = -GPS_coord_to_degrees("015.9960");

    // when
    addGPSCoordinates(hottGPSMessage, longitude, latitude);

    // then
    EXPECT_EQ(hottGPSMessage->pos_NS, 0);
    EXPECT_EQ(hottGPSMessage->pos_NS_dm_H << 8 | hottGPSMessage->pos_NS_dm_L, 5156);
    EXPECT_EQ(hottGPSMessage->pos_NS_sec_H << 8 | hottGPSMessage->pos_NS_sec_L, 3886);

    EXPECT_EQ(hottGPSMessage->pos_EW, 1);
    EXPECT_EQ((int16_t)(hottGPSMessage->pos_EW_dm_H << 8 | hottGPSMessage->pos_EW_dm_L), -15);
    EXPECT_EQ((int16_t)(hottGPSMessage->pos_EW_sec_H << 8 | hottGPSMessage->pos_EW_sec_L), -9960);
}


TEST(TelemetryHottTest, UpdateGPSCoordinates3)
{
    // given
    HOTT_GPS_MSG_t *hottGPSMessage = getGPSMessageForTest();

    int32_t longitude = -GPS_coord_to_degrees("17999.9999");
    int32_t latitude = GPS_coord_to_degrees("8999.9999");

    // when
    addGPSCoordinates(hottGPSMessage, longitude, latitude);

    // then
    EXPECT_EQ(hottGPSMessage->pos_NS, 1);
    EXPECT_EQ((int16_t)(hottGPSMessage->pos_NS_dm_H << 8 | hottGPSMessage->pos_NS_dm_L), -18039);
    EXPECT_EQ((int16_t)(hottGPSMessage->pos_NS_sec_H << 8 | hottGPSMessage->pos_NS_sec_L), -9999);

    EXPECT_EQ(hottGPSMessage->pos_EW, 0);
    EXPECT_EQ((int16_t)(hottGPSMessage->pos_EW_dm_H << 8 | hottGPSMessage->pos_EW_dm_L), 9039);
    EXPECT_EQ((int16_t)(hottGPSMessage->pos_EW_sec_H << 8 | hottGPSMessage->pos_EW_sec_L), 9999);
}

/*
TEST(TelemetryHottTest, PrepareGPSMessage_Altitude1m)
{
    // given
    HOTT_GPS_MSG_t *hottGPSMessage = getGPSMessageForTest();

    stateFlags = GPS_FIX;
    uint16_t altitudeInMeters = 1;
    GPS_altitude = altitudeInMeters * (1 / 0.1f); // 1 = 0.1m

    // when
    hottPrepareGPSResponse(hottGPSMessage);

    // then
    EXPECT_EQ((int16_t)(hottGPSMessage->altitude_H << 8 | hottGPSMessage->altitude_L), 1 + HOTT_GPS_ALTITUDE_OFFSET);
}
*/

TEST(TelemetryHottTest, PrepareGPSMessage_Directions)
{
    // given
    HOTT_GPS_MSG_t *hottGPSMessage = getGPSMessageForTest();
    stateFlags = GPS_FIX;
    gpsSol.numSat = 10;

    // direction to home and ground course are degrees * 10, HoTT sends 2 degree steps
    GPS_directionToHome = 3000; // 300 degrees, more than fits a byte in whole degrees
    gpsSol.groundCourse = 900;  // 90 degrees

    // when
    hottPrepareGPSResponse(hottGPSMessage);

    // then
    EXPECT_EQ(hottGPSMessage->home_direction, 150);
    EXPECT_EQ(hottGPSMessage->flight_direction, 45);

    // given
    GPS_directionToHome = 3590; // 359 degrees
    gpsSol.groundCourse = 3599;

    // when
    hottPrepareGPSResponse(hottGPSMessage);

    // then
    EXPECT_EQ(hottGPSMessage->home_direction, 179);
    EXPECT_EQ(hottGPSMessage->flight_direction, 179);
}

TEST(TelemetryHottTest, PrepareGPSMessage_NoFixClearsDirections)
{
    // given a message that was last sent with a fix
    HOTT_GPS_MSG_t *hottGPSMessage = getGPSMessageForTest();
    stateFlags = GPS_FIX;
    gpsSol.numSat = 10;
    GPS_directionToHome = 3000;
    gpsSol.groundCourse = 900;
    hottPrepareGPSResponse(hottGPSMessage);

    // when the fix is lost
    stateFlags = 0;
    hottPrepareGPSResponse(hottGPSMessage);

    // then
    EXPECT_EQ(hottGPSMessage->gps_fix_char, '-');
    EXPECT_EQ(hottGPSMessage->home_direction, 0);
    EXPECT_EQ(hottGPSMessage->flight_direction, 0);
}

static void expectClimbrate(int32_t vario, uint16_t climbrate, uint8_t climbrate3s)
{
    uint8_t climbrateL = 0;
    uint8_t climbrateH = 0;
    uint8_t encoded3s = 0;

    hottEncodeClimbrate(vario, &climbrateL, &climbrateH, &encoded3s);

    EXPECT_EQ(climbrateH << 8 | climbrateL, climbrate) << "vario " << vario;
    EXPECT_EQ(encoded3s, climbrate3s) << "vario " << vario;
}

TEST(TelemetryHottTest, EncodeClimbrate)
{
    // vario in cm/s; climbrate in 0.01 m/s, 30000 = 0 m/s; climbrate3s in m/3s, 120 = 0 m/3s
    expectClimbrate(0, 30000, 120);
    expectClimbrate(100, 30100, 123);    // 1 m/s = 3 m/3s
    expectClimbrate(-100, 29900, 117);
    expectClimbrate(4500, 34500, 255);   // highest value that fits the byte
    expectClimbrate(-4000, 26000, 0);    // lowest value that fits the byte
    expectClimbrate(6000, 36000, 255);   // limited, does not wrap
    expectClimbrate(-5000, 25000, 0);    // limited, does not wrap
}

TEST(TelemetryHottTest, PrepareGPSMessage_ClimbrateWithAndWithoutFix)
{
    // given
    HOTT_GPS_MSG_t *hottGPSMessage = getGPSMessageForTest();
    testVario = 200; // 2 m/s
    stateFlags = GPS_FIX;
    gpsSol.numSat = 10;

    // when
    hottPrepareGPSResponse(hottGPSMessage);

    // then
    EXPECT_EQ(hottGPSMessage->climbrate_H << 8 | hottGPSMessage->climbrate_L, 30200);
    EXPECT_EQ(hottGPSMessage->climbrate3s, 126);

    // given the fix is lost, the climb rate is still reported
    stateFlags = 0;
    testVario = -300; // -3 m/s

    // when
    hottPrepareGPSResponse(hottGPSMessage);

    // then
    EXPECT_EQ(hottGPSMessage->climbrate_H << 8 | hottGPSMessage->climbrate_L, 29700);
    EXPECT_EQ(hottGPSMessage->climbrate3s, 111);
    testVario = 0;
}

static void checkTaskRateRaisedAndRestored(timeDelta_t basePeriodUs)
{
    // given HoTT telemetry on a port, opened at boot before tasksInit() sets the base rate
    testTelemetryProviderPort = SERIAL_PORT_USART1;
    testTelemetryTaskPeriodUs = TASK_PERIOD_HZ(250);
    testTelemetryEnabled = true;
    initHoTTTelemetry();
    checkHoTTTelemetryState();
    testTelemetryTaskPeriodUs = basePeriodUs; // tasksInit()

    // when the telemetry task runs
    handleHoTTTelemetry(0);

    // then it runs at 1 kHz, so the bytes are sent about 1 ms apart
    EXPECT_EQ(testTelemetryTaskPeriodUs, TASK_PERIOD_HZ(1000));

    // when the port is freed again
    testTelemetryEnabled = false;
    checkHoTTTelemetryState();

    // then the task is back at its base rate
    EXPECT_EQ(testTelemetryTaskPeriodUs, basePeriodUs);

    testTelemetryProviderPort = SERIAL_PORT_NONE;
    testTelemetryEnabled = true;
}

TEST(TelemetryHottTest, TaskRateRaisedWhileHottTelemetryIsEnabled)
{
    checkTaskRateRaisedAndRestored(TASK_PERIOD_HZ(250)); // default
    checkTaskRateRaisedAndRestored(TASK_PERIOD_HZ(500)); // CRSF and Jeti receivers
}

// STUBS

extern "C" {

int16_t debug[DEBUG16_VALUE_COUNT];

uint8_t stateFlags;

uint16_t batteryWarningVoltage;
uint8_t useHottAlarmSoundPeriod (void) { return 0; }


gpsSolutionData_t gpsSol;
uint16_t GPS_distanceToHome;        // distance to home point in meters
int16_t GPS_directionToHome;        // direction to home or hol point in degrees


uint32_t fixedMillis = 0;

baro_t baro;

int32_t getEstimatedAltitudeCm() { return 0; }
int16_t testVario = 0;
int16_t getEstimatedVario() { return testVario; }

uint32_t millis(void)
{
    return fixedMillis;
}

uint32_t micros(void) { return 0; }

timeDelta_t testTelemetryTaskPeriodUs = TASK_PERIOD_HZ(250);

void getTaskInfo(taskId_e taskId, taskInfo_t *taskInfo)
{
    UNUSED(taskId);
    taskInfo->desiredPeriodUs = testTelemetryTaskPeriodUs;
}

void rescheduleTask(taskId_e taskId, timeDelta_t newPeriodUs)
{
    UNUSED(taskId);
    testTelemetryTaskPeriodUs = newPeriodUs;
}

static serialPort_t testHottPort;

uint32_t serialRxBytesWaiting(const serialPort_t *instance)
{
    UNUSED(instance);
    return 0;
}

uint32_t serialTxBytesFree(const serialPort_t *instance)
{
    UNUSED(instance);
    return 0;
}

uint8_t serialRead(serialPort_t *instance)
{
    UNUSED(instance);
    return 0;
}

void serialWrite(serialPort_t *instance, uint8_t ch)
{
    UNUSED(instance);
    UNUSED(ch);
}

void serialSetMode(serialPort_t *instance, portMode_e mode)
{
    UNUSED(instance);
    UNUSED(mode);
}

serialPort_t *openSerialPort(serialPortIdentifier_e identifier, serialPortFunction_e functionMask, serialReceiveCallbackPtr callback, void *callbackData, uint32_t baudRate, portMode_e mode, portOptions_e options)
{
    UNUSED(identifier);
    UNUSED(functionMask);
    UNUSED(baudRate);
    UNUSED(callback);
    UNUSED(callbackData);
    UNUSED(mode);
    UNUSED(options);

    testHottPort.identifier = identifier;
    return &testHottPort;
}

void closeSerialPort(serialPort_t *serialPort)
{
    UNUSED(serialPort);
}

bool sensors(uint32_t mask)
{
    UNUSED(mask);
    return false;
}

bool testTelemetryEnabled = true;

bool telemetryDetermineEnabledState(portSharing_e)
{
    return testTelemetryEnabled;
}

bool telemetryIsSensorEnabled(sensor_e sensor)
{
    UNUSED(sensor);
    return true;
}

portSharing_e determinePortSharing(serialPortIdentifier_e, serialPortFunction_e)
{
    return PORTSHARING_NOT_SHARED;
}

serialPortIdentifier_e testTelemetryProviderPort = SERIAL_PORT_NONE;

serialPortIdentifier_e telemetryProviderPort(uint8_t)
{
    return testTelemetryProviderPort;
}

batteryState_e getBatteryState(void)
{
    return BATTERY_OK;
}

batteryState_e getVoltageState(void)
{
    return BATTERY_OK;
}

batteryState_e getConsumptionState(void)
{
    return BATTERY_OK;
}

uint16_t getBatteryVoltage(void)
{
    return testBatteryVoltage;
}

uint16_t getLegacyBatteryVoltage(void)
{
    return (testBatteryVoltage + 5) / 10;
}

int32_t getAmperage(void)
{
    return testAmperage;
}

int32_t getMAhDrawn(void)
{
    return testMAhDrawn;
}

}
