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
    #include "common/maths.h"
    #include "common/vector.h"
    #include "config/feature.h"
    #include "drivers/time.h"
    #include "fc/runtime_config.h"
    #include "io/beeper.h"
    #include "io/dashboard.h"
    #include "io/gps.h"
    #include "io/serial.h"
    #include "scheduler/scheduler.h"

    int16_t debug[DEBUG16_VALUE_COUNT];
    uint8_t debugMode;
    const uint32_t baudRates[BAUD_COUNT] = { 0 };

    timeUs_t micros(void) { return 0; }
    timeMs_t millis(void) { return 0; }
    uint32_t clockMicrosToCycles(uint32_t) { return 0; }
    uint32_t getCycleCounter(void) { return 0; }
    void beeper(beeperMode_e) {}
    void beeperConfirmationBeeps(uint8_t) {}
    void dashboardShowFixedPage(pageId_e) {}
    void dashboardUpdate(timeUs_t) {}
    bool featureIsEnabled(const uint32_t) { return true; }
    void rescheduleTask(taskId_e, timeDelta_t) {}
    void schedulerSetNextStateTime(timeDelta_t) {}

    bool isSerialTransmitBufferEmpty(const serialPort_t *) { return true; }
    baudRate_e lookupBaudRateIndex(uint32_t) { return BAUD_AUTO; }
    serialPort_t *openSerialPort(serialPortIdentifier_e, serialPortFunction_e, serialReceiveCallbackPtr,
        void *, uint32_t, portMode_e, portOptions_e) { return NULL; }
    uint32_t serialGetBaudRate(serialPort_t *) { return 0; }
    void serialPassthrough(serialPort_t *, serialPort_t *, serialConsumer *, serialConsumer *) {}
    void serialPrint(serialPort_t *, const char *) {}
    uint8_t serialRead(serialPort_t *) { return 0; }
    uint32_t serialRxBytesWaiting(const serialPort_t *) { return 0; }
    void serialSetBaudRate(serialPort_t *, uint32_t) {}
    void serialSetMode(serialPort_t *, portMode_e) {}
    serialType_e serialType(serialPortIdentifier_e) { return SERIALTYPE_INVALID; }
    void serialWrite(serialPort_t *, uint8_t) {}
    void serialWriteBuf(serialPort_t *, const uint8_t *, int) {}
    void waitForSerialPortToFinishTransmitting(serialPort_t *) {}
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

static float cosOfLatitude(int32_t lat)
{
    return cosf(lat / (float)GPS_DEGREES_DIVIDER * (float)M_PI / 180.0f);
}

// Position 47.3977420 N, 8.5455940 E; offsets use 111319.49 m per degree
TEST(GpsDistanceTest, ScalesLongitudeByTheGivenLatitude)
{
    const gpsLocation_t from = { .lat = 473977420, .lon = 85455940, .altCm = 0 };
    const float cosLat = cosOfLatitude(from.lat);
    uint32_t distanceCm;
    int32_t bearing;

    // 150 m east: longitude delta is 150 / (111319.49 * cos(47.3977420 deg)) degrees
    const gpsLocation_t east = { .lat = 473977420, .lon = 85455940 + 19910, .altCm = 0 };
    GPS_distance_cm_bearing_cosLat(&from, &east, cosLat, false, &distanceCm, &bearing);
    EXPECT_NEAR(15000, distanceCm, 150);
    EXPECT_NEAR(9000, bearing, 100);

    // 200 m north
    const gpsLocation_t north = { .lat = 473977420 + 17966, .lon = 85455940, .altCm = 0 };
    GPS_distance_cm_bearing_cosLat(&from, &north, cosLat, false, &distanceCm, &bearing);
    EXPECT_NEAR(20000, distanceCm, 200);
    EXPECT_TRUE(bearing < 100 || bearing > 35900);

    // 1500 m north-east
    const gpsLocation_t northEast = { .lat = 473977420 + 95281, .lon = 85455940 + 140786, .altCm = 0 };
    GPS_distance_cm_bearing_cosLat(&from, &northEast, cosLat, false, &distanceCm, &bearing);
    EXPECT_NEAR(150000, distanceCm, 1500);
    EXPECT_NEAR(4500, bearing, 100);
}

// Position 17 S, 179.9 E; the other point is 0.2 degrees further east, across the 180 degree meridian
TEST(GpsDistanceTest, TakesTheShortWayAcrossTheMeridian)
{
    const gpsLocation_t west = { .lat = -170000000, .lon = 1799000000, .altCm = 0 };
    const gpsLocation_t east = { .lat = -170000000, .lon = -1799000000, .altCm = 0 };
    const float cosLat = cosOfLatitude(west.lat);
    uint32_t distanceCm;
    int32_t bearing;

    // 0.2 * 111319.49 m * cos(17 deg) = 21291 m
    GPS_distance_cm_bearing_cosLat(&west, &east, cosLat, false, &distanceCm, &bearing);
    EXPECT_NEAR(2129100, distanceCm, 21000);
    EXPECT_NEAR(9000, bearing, 100);

    GPS_distance_cm_bearing_cosLat(&east, &west, cosLat, false, &distanceCm, &bearing);
    EXPECT_NEAR(2129100, distanceCm, 21000);
    EXPECT_NEAR(27000, bearing, 100);
}

// +180 and -180 are the same meridian; the raw difference of 360 degrees does not fit in int32_t
TEST(GpsDistanceTest, OppositeLongitudeLimitsAreTheSameMeridian)
{
    const gpsLocation_t a = { .lat = 0, .lon = 1800000000, .altCm = 0 };
    const gpsLocation_t b = { .lat = 0, .lon = -1800000000, .altCm = 0 };
    uint32_t distanceCm;
    int32_t bearing;

    GPS_distance_cm_bearing_cosLat(&a, &b, 1.0f, false, &distanceCm, &bearing);
    EXPECT_EQ(0u, distanceCm);
    GPS_distance_cm_bearing_cosLat(&b, &a, 1.0f, false, &distanceCm, &bearing);
    EXPECT_EQ(0u, distanceCm);
}

// The 2D vector uses the same meridian wrap. Before the shared helper, the int32_t difference of
// 359.8 degrees overflowed and gave a large West-East distance.
TEST(GpsDistanceTest, Distance2dTakesTheShortWayAcrossTheMeridian)
{
    const gpsLocation_t west = { .lat = 0, .lon = 1799000000, .altCm = 0 };
    const gpsLocation_t east = { .lat = 0, .lon = -1799000000, .altCm = 0 };
    vector2_t distance;

    // GPS_cosLat is 1 until a home position is set: 0.2 degrees at the equator is 22264 m
    GPS_distance2d(&west, &east, &distance);
    EXPECT_NEAR(2226390, distance.x, 22000);
    EXPECT_NEAR(0, distance.y, 1);

    GPS_distance2d(&east, &west, &distance);
    EXPECT_NEAR(-2226390, distance.x, 22000);
}
