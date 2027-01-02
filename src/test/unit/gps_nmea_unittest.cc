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

#include <stdint.h>
#include <stdio.h>
#include <string.h>

extern "C" {
    #include "platform.h"

    #include "build/debug.h"
    #include "common/time.h"
    #include "config/feature.h"
    #include "drivers/time.h"
    #include "fc/runtime_config.h"
    #include "io/beeper.h"
    #include "io/dashboard.h"
    #include "io/gps.h"
    #include "io/serial.h"
    #include "pg/gps.h"
    #include "scheduler/scheduler.h"

    bool gpsNewFrameNMEA(char c);
    uint32_t grab_fields(const char *src, uint8_t mult);
    extern uint8_t nmeaFixMode;

    int16_t debug[DEBUG16_VALUE_COUNT];
    uint8_t debugMode;
    const uint32_t baudRates[BAUD_COUNT] = { 0 };

    timeUs_t micros(void) { return 0; }
    static timeMs_t fakeMillis;
    timeMs_t millis(void) { return fakeMillis; }
    uint32_t clockMicrosToCycles(uint32_t) { return 0; }
    static dateTime_t rtcDateTime; // the last date and time given to the RTC
    bool rtcHasTime(void) { return false; }
    bool rtcSetDateTime(dateTime_t *dt) { rtcDateTime = *dt; return true; }
    uint32_t getCycleCounter(void) { return 0; }
    void beeper(beeperMode_e) {}
    void beeperConfirmationBeeps(uint8_t) {}
    void dashboardShowFixedPage(pageId_e) {}
    void dashboardUpdate(timeUs_t) {}
    bool featureIsEnabled(const uint32_t) { return true; }
    void rescheduleTask(taskId_e, timeDelta_t) {}
    void schedulerSetNextStateTime(timeDelta_t) {}

    static serialPort_t fakeGpsPort;
    static char transmitted[256];
    static int transmittedLen;

    bool isSerialTransmitBufferEmpty(const serialPort_t *) { return true; }
    baudRate_e lookupBaudRateIndex(uint32_t) { return BAUD_AUTO; }
    serialPort_t *openSerialPort(serialPortIdentifier_e, serialPortFunction_e, serialReceiveCallbackPtr,
        void *, uint32_t, portMode_e, portOptions_e) { return &fakeGpsPort; }
    uint32_t serialGetBaudRate(serialPort_t *) { return 0; }
    void serialPassthrough(serialPort_t *, serialPort_t *, serialConsumer *, serialConsumer *) {}
    void serialPrint(serialPort_t *, const char *) {}
    uint8_t serialRead(serialPort_t *) { return 0; }
    uint32_t serialRxBytesWaiting(const serialPort_t *) { return 0; }
    void serialSetBaudRate(serialPort_t *, uint32_t) {}
    void serialSetMode(serialPort_t *, portMode_e) {}
    serialType_e serialType(serialPortIdentifier_e) { return SERIALTYPE_INVALID; }
    void serialWrite(serialPort_t *, uint8_t) {}
    void serialWriteBuf(serialPort_t *, const uint8_t *data, int len)
    {
        memcpy(transmitted + transmittedLen, data, len);
        transmittedLen += len;
        transmitted[transmittedLen] = '\0';
    }
    void waitForSerialPortToFinishTransmitting(serialPort_t *) {}
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

class GpsNmeaTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        stateFlags = 0;
        memset(&gpsSol, 0, sizeof(gpsSol));
        memset(&gpsData, 0, sizeof(gpsData));
        gpsConfigMutable()->provider = GPS_NMEA;
        gpsConfigMutable()->gps_uart = SERIAL_PORT_NONE;
        gpsConfigMutable()->nmeaCustomCommands[0] = '\0';
        transmittedLen = 0;
        transmitted[0] = '\0';
        nmeaFixMode = 0;
        memset(&rtcDateTime, 0, sizeof(rtcDateTime));
        fakeMillis += 10000;
    }

    bool feed(const char *body, bool corrupt = false)
    {
        uint8_t checksum = 0;
        for (const char *p = body; *p; p++) {
            checksum ^= *p;
        }
        if (corrupt) {
            checksum ^= 0xFF;
        }
        char sentence[128];
        snprintf(sentence, sizeof(sentence), "$%s*%02X\r\n", body, checksum);
        bool nav = false;
        for (const char *p = sentence; *p; p++) {
            nav |= gpsNewFrameNMEA(*p);
        }
        return nav;
    }
};

static const char *GGA_FIX = "GNGGA,123519.00,4807.03800,N,01131.00000,E,1,08,0.9,545.4,M,46.9,M,,";
static const char *GGA_NO_FIX = "GNGGA,123519.00,,,,,0,00,99.99,,,,,,";
static const char *GSA_2D = "GNGSA,A,2,04,05,09,,,,,,,,,,2.5,1.3,2.1";
static const char *GSA_3D = "GNGSA,A,3,04,05,09,12,24,,,,,,,,2.5,1.3,2.1";
static const char *GSA_NONE = "GNGSA,A,1,,,,,,,,,,,,,99.99,99.99,99.99";

TEST_F(GpsNmeaTest, GgaFixWithoutGsaIsAFix)
{
    EXPECT_TRUE(feed(GGA_FIX));
    EXPECT_TRUE(STATE(GPS_FIX));
    EXPECT_EQ(gpsSol.numSat, 8);
    EXPECT_EQ(gpsSol.llh.altCm, 54540);
}

TEST_F(GpsNmeaTest, GgaNoFixIsNoFix)
{
    feed(GGA_NO_FIX);
    EXPECT_FALSE(STATE(GPS_FIX));
}

TEST_F(GpsNmeaTest, Gsa3dKeepsTheFix)
{
    feed(GSA_3D);
    feed(GGA_FIX);
    EXPECT_TRUE(STATE(GPS_FIX));
}

TEST_F(GpsNmeaTest, Gsa2dIsNoFix)
{
    feed(GSA_2D);
    feed(GGA_FIX);
    EXPECT_FALSE(STATE(GPS_FIX));

    feed(GSA_3D);
    feed(GGA_FIX);
    EXPECT_TRUE(STATE(GPS_FIX));
}

TEST_F(GpsNmeaTest, GsaNoFixIsNoFix)
{
    feed(GSA_NONE);
    feed(GGA_FIX);
    EXPECT_FALSE(STATE(GPS_FIX));
}

TEST_F(GpsNmeaTest, BadChecksumDoesNotChangeTheFix)
{
    feed(GSA_3D);
    feed(GGA_FIX);
    ASSERT_TRUE(STATE(GPS_FIX));

    const char *corrupt = "$GNGGA,123519.00,,,,,0,00,99.99,,,,,,*00\r\n";
    for (const char *p = corrupt; *p; p++) {
        gpsNewFrameNMEA(*p);
    }
    EXPECT_TRUE(STATE(GPS_FIX));
}

TEST_F(GpsNmeaTest, BadChecksumGsaDoesNotChangeTheFixMode)
{
    feed(GSA_3D);
    feed(GGA_FIX);
    ASSERT_TRUE(STATE(GPS_FIX));

    feed(GSA_2D, true);
    feed(GGA_FIX);
    EXPECT_TRUE(STATE(GPS_FIX));

    feed(GSA_2D);
    feed(GGA_FIX);
    ASSERT_FALSE(STATE(GPS_FIX));

    feed(GSA_3D, true);
    feed(GGA_FIX);
    EXPECT_FALSE(STATE(GPS_FIX));
}

TEST_F(GpsNmeaTest, StaleGsaModeExpiresWhenGsaStops)
{
    feed(GSA_2D);
    feed(GGA_FIX);
    EXPECT_FALSE(STATE(GPS_FIX));

    fakeMillis += 1000;
    feed(GGA_FIX);
    EXPECT_FALSE(STATE(GPS_FIX));

    fakeMillis += 1500;
    feed(GGA_FIX);
    EXPECT_TRUE(STATE(GPS_FIX));
}

TEST_F(GpsNmeaTest, AllCustomCommandsAreSentInOrderAndReplayedAfterReconnect)
{
    gpsConfigMutable()->gps_uart = SERIAL_PORT_USART1;
    gpsConfigMutable()->gps_baud = BAUD_57600;
    strcpy(gpsConfigMutable()->nmeaCustomCommands, "CMD1 CMD2 CMD3");

    gpsInit();
    gpsUpdate(0); // DETECT_BAUD to CHANGE_BAUD
    EXPECT_EQ(gpsData.state, GPS_STATE_CHANGE_BAUD);

    fakeMillis += 500;
    gpsUpdate(0); // set the baud rate
    EXPECT_STREQ(transmitted, "");

    fakeMillis += 499;
    gpsUpdate(0); // the 500 ms wait has not elapsed yet
    EXPECT_STREQ(transmitted, "");

    fakeMillis += 1;
    gpsUpdate(0);
    EXPECT_STREQ(transmitted, "CMD1\r\n");
    EXPECT_EQ(gpsData.state, GPS_STATE_CHANGE_BAUD);

    fakeMillis += 500;
    gpsUpdate(0);
    EXPECT_STREQ(transmitted, "CMD1\r\nCMD2\r\n");
    EXPECT_EQ(gpsData.state, GPS_STATE_CHANGE_BAUD);

    fakeMillis += 500;
    gpsUpdate(0);
    EXPECT_STREQ(transmitted, "CMD1\r\nCMD2\r\nCMD3\r\n");
    EXPECT_EQ(gpsData.state, GPS_STATE_RECEIVING_DATA);

    // Lose the link, then reconnect. The full list must be sent again.
    fakeMillis += 2501;
    gpsUpdate(0);
    EXPECT_EQ(gpsData.state, GPS_STATE_LOST_COMMUNICATION);

    gpsUpdate(0);
    EXPECT_EQ(gpsData.state, GPS_STATE_DETECT_BAUD);

    fakeMillis += 500;
    gpsUpdate(0); // DETECT_BAUD to CHANGE_BAUD
    fakeMillis += 500;
    gpsUpdate(0); // set the baud rate

    for (int i = 0; i < 3; i++) {
        fakeMillis += 500;
        gpsUpdate(0);
    }
    EXPECT_STREQ(transmitted,
        "CMD1\r\nCMD2\r\nCMD3\r\nCMD1\r\nCMD2\r\nCMD3\r\n");
    EXPECT_EQ(gpsData.state, GPS_STATE_RECEIVING_DATA);
}

TEST_F(GpsNmeaTest, RmcSetsTheRtcWithHundredthsAsMilliseconds)
{
    // hhmmss.ss and ddmmyy: 12:35:19.47 on 4 November 2026
    feed("GNRMC,123519.47,A,4807.03800,N,01131.00000,E,022.4,084.4,041126,003.1,W");

    EXPECT_EQ(rtcDateTime.year, 2026);
    EXPECT_EQ(rtcDateTime.month, 11);
    EXPECT_EQ(rtcDateTime.day, 4);
    EXPECT_EQ(rtcDateTime.hours, 12);
    EXPECT_EQ(rtcDateTime.minutes, 35);
    EXPECT_EQ(rtcDateTime.seconds, 19);
    EXPECT_EQ(rtcDateTime.millis, 470) << "the last two digits of the time field are hundredths";
}

TEST_F(GpsNmeaTest, GrabFieldsScalesToTheRequestedDecimals)
{
    static const struct {
        const char *field;
        uint8_t mult;
        uint32_t expected;
    } cases[] = {
        // exactly the assumed number of decimals
        { "123.4",     1, 1234 },
        { "22.4",      1, 224 },
        { "123519.00", 2, 12351900 },
        { "1.50",      2, 150 },
        // more decimals than asked for: truncated, not rounded
        { "123.45",    1, 1234 },
        { "0.004",     1, 0 },
        { "123519.123", 2, 12351912 },
        // fewer decimals than asked for: padded
        { "123",       1, 1230 },
        { "22",        1, 220 },
        { "123519",    2, 12351900 },
        { "123519.5",  2, 12351950 },
        { "1.5",       2, 150 },
        { "1",         2, 100 },
        // integer fields
        { "12",        0, 12 },
        { "12.9",      0, 12 },
        { "",          0, 0 },
        { "",          2, 0 },
        // sign
        { "-12.3",     1, (uint32_t)-123 },
        { "-5",        1, (uint32_t)-50 },
        // 15 characters, the most the parser stores in a field
        { "1234567.8901234", 2, 123456789 },
        { "0000000000000.5", 2, 50 },
        { "1234567890.0000", 0, 1234567890 },
        // a value that does not fit gives 0
        { "4294967295",      0, 4294967295u },
        { "4294967296",      0, 0 },
        { "999999999999999", 1, 0 },
        { "4294967295",      1, 0 },
        { "429496729.6",     2, 0 },
    };

    for (const auto &c : cases) {
        EXPECT_EQ(grab_fields(c.field, c.mult), c.expected) << "field \"" << c.field << "\" mult " << (int)c.mult;
    }
}

TEST_F(GpsNmeaTest, GgaAltitudeIsScaledWhateverTheDecimalCount)
{
    static const struct {
        const char *altitude;
        int32_t expectedCm;
    } cases[] = {
        { "545.4",        54540 },
        { "545",          54500 },
        { "545.432",      54540 },
        { "-12.3",        -1230 },
        // the largest magnitude whose centimetres fit, then values that do not
        { "21474836.4",   2147483640 },
        { "-21474836.4",  -2147483640 },
        { "42949673",     0 },
        { "429496729.5",  0 },
        { "-429496729.5", 0 },
    };

    for (const auto &c : cases) {
        char sentence[96];
        snprintf(sentence, sizeof(sentence), "GNGGA,123519.00,4807.03800,N,01131.00000,E,1,08,0.9,%s,M,46.9,M,,", c.altitude);
        feed(sentence);
        EXPECT_EQ(gpsSol.llh.altCm, c.expectedCm) << c.altitude;
    }
}

TEST_F(GpsNmeaTest, RmcSpeedIsScaledWhateverTheDecimalCount)
{
    feed("GNRMC,123519.00,A,4807.03800,N,01131.00000,E,22.4,084.4,041126,003.1,W");
    EXPECT_EQ(gpsSol.groundSpeed, 1152) << "22.4 kn in cm/s";

    feed("GNRMC,123519.00,A,4807.03800,N,01131.00000,E,22,084.4,041126,003.1,W");
    EXPECT_EQ(gpsSol.groundSpeed, 1131) << "22 kn in cm/s";
}

TEST_F(GpsNmeaTest, RmcTimeIsScaledWhateverTheDecimalCount)
{
    static const struct {
        const char *time;
        uint16_t millis;
    } cases[] = {
        { "123519.00",  0 },
        { "123519.5",   500 },
        { "123519",     0 },
        { "123519.123", 120 },
    };

    for (const auto &c : cases) {
        memset(&rtcDateTime, 0, sizeof(rtcDateTime));
        char sentence[96];
        snprintf(sentence, sizeof(sentence), "GNRMC,%s,A,4807.03800,N,01131.00000,E,22.4,084.4,041126,003.1,W", c.time);
        feed(sentence);
        EXPECT_EQ(rtcDateTime.hours, 12) << c.time;
        EXPECT_EQ(rtcDateTime.minutes, 35) << c.time;
        EXPECT_EQ(rtcDateTime.seconds, 19) << c.time;
        EXPECT_EQ(rtcDateTime.millis, c.millis) << c.time;
    }
}

TEST_F(GpsNmeaTest, GsvMessageNumberPastTheLimitIsIgnored)
{
    memset(GPS_svinfo, 0, sizeof(GPS_svinfo));

    // Message 1 fills satellite 1.
    feed("GPGSV,3,1,12,07,40,060,45");
    EXPECT_EQ(1, GPS_svinfo[0].chn);
    EXPECT_EQ(7, GPS_svinfo[0].svid);
    EXPECT_EQ(45, GPS_svinfo[0].cno);

    // Message 65 gives satellite 1 + 4 * 64 = 257. The parser must ignore it.
    // A uint8_t index wraps 257 to 1 and overwrites satellite 1.
    feed("GPGSV,3,65,12,99,40,060,11");
    EXPECT_EQ(1, GPS_svinfo[0].chn);
    EXPECT_EQ(7, GPS_svinfo[0].svid);
    EXPECT_EQ(45, GPS_svinfo[0].cno);
}
