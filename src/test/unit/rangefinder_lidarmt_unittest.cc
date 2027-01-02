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
#include <string.h>

#include <deque>
#include <vector>

extern "C" {
    #include "platform.h"

    #include "common/crc.h"
    #include "drivers/opticalflow/opticalflow.h"
    #include "drivers/rangefinder/rangefinder.h"
    #include "drivers/rangefinder/rangefinder_lidarmt.h"
    #include "io/serial.h"
    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "sensors/opticalflow.h"
    #include "sensors/rangefinder.h"

    PG_REGISTER(rangefinderConfig_t, rangefinderConfig, PG_RANGEFINDER_CONFIG, 0);
    PG_REGISTER(opticalflowConfig_t, opticalflowConfig, PG_OPTICALFLOW_CONFIG, 0);

    static uint32_t fakeMicros;
    uint32_t micros(void) { return fakeMicros; }
    uint32_t millis(void) { return fakeMicros / 1000; }

    static serialPort_t testPort;
    static int portOpens;
    static std::deque<uint8_t> rxBytes;
    static unsigned heartbeats;

    serialPort_t *openSerialPort(serialPortIdentifier_e, serialPortFunction_e, serialReceiveCallbackPtr,
        void *, uint32_t, portMode_e, portOptions_e)
    {
        portOpens++;
        return &testPort;
    }
    uint32_t serialRxBytesWaiting(const serialPort_t *) { return rxBytes.size(); }
    uint8_t serialRead(serialPort_t *)
    {
        const uint8_t c = rxBytes.front();
        rxBytes.pop_front();
        return c;
    }
    void serialWriteBuf(serialPort_t *, const uint8_t *, int) { heartbeats++; }
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

#define MSP_UNITS_PER_RAD 228.0f

// Captured from a BETAFPV BTF01 on its factory setting
static const std::vector<uint8_t> capturedNoRange = {
    0x24, 0x58, 0x3C, 0x00, 0x01, 0x1F, 0x05, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x18 };
static const std::vector<uint8_t> captured27mm = {
    0x24, 0x58, 0x3C, 0x00, 0x01, 0x1F, 0x05, 0x00, 0xFF, 0x1B, 0x00, 0x00, 0x00, 0xA6 };
static const std::vector<uint8_t> capturedFcVariantRequest = {
    0x24, 0x58, 0x3C, 0x00, 0x02, 0x00, 0x00, 0x00, 0x8A };

static void queue(const std::vector<uint8_t> &bytes)
{
    rxBytes.insert(rxBytes.end(), bytes.begin(), bytes.end());
}

static void putLe(std::vector<uint8_t> &v, uint32_t x, int size)
{
    for (int i = 0; i < size; i++) {
        v.push_back((uint8_t)(x >> (8 * i)));
    }
}

static std::vector<uint8_t> mspFrame(uint16_t function, const std::vector<uint8_t> &payload)
{
    std::vector<uint8_t> f = { '$', 'X', '<', 0 };
    putLe(f, function, 2);
    putLe(f, payload.size(), 2);
    f.insert(f.end(), payload.begin(), payload.end());
    f.push_back(crc8_dvb_s2_update(0, &f[3], f.size() - 3));
    return f;
}

static void queueMspRange(int32_t mm)
{
    std::vector<uint8_t> p = { 255 };
    putLe(p, mm, 4);
    queue(mspFrame(0x1F01, p));
}

static void queueMspFlow(uint8_t quality, int32_t x, int32_t y)
{
    std::vector<uint8_t> p = { quality };
    putLe(p, x, 4);
    putLe(p, y, 4);
    queue(mspFrame(0x1F02, p));
}

static void queueMicolink(uint32_t mm, int16_t velX, int16_t velY, uint8_t quality)
{
    std::vector<uint8_t> f = { 0xEF, 0x0F, 0, 81, 0, 20 };
    putLe(f, 0, 4);
    putLe(f, mm, 4);
    putLe(f, 0x00010000, 4);    // strength, precision, distance status, reserved
    putLe(f, (uint16_t)velX, 2);
    putLe(f, (uint16_t)velY, 2);
    f.push_back(quality);
    f.push_back(1);             // flow status
    putLe(f, 0, 2);
    uint8_t sum = 0;
    for (uint8_t b : f) {
        sum += b;
    }
    f.push_back(sum);
    queue(f);
}

class LidarMtTest : public ::testing::Test {
protected:
    rangefinderDev_t rf;
    opticalflowDev_t of;

    void SetUp() override
    {
        rxBytes.clear();
        fakeMicros += 10000000;
        rangefinderConfigMutable()->rangefinder_uart = SERIAL_PORT_USART1;
        opticalflowConfigMutable()->opticalflow_uart = SERIAL_PORT_USART1;

        memset(&rf, 0, sizeof(rf));
        memset(&of, 0, sizeof(of));
        ASSERT_TRUE(mtRangefinderDetect(&rf, RANGEFINDER_MTF02));
        ASSERT_TRUE(mtOpticalflowDetect(&of, RANGEFINDER_MTF02));
        rf.init(&rf);
        of.init(&of);
        heartbeats = 0;
    }

    opticalflowData_t readFlow(void)
    {
        opticalflowData_t data;
        of.update(&of);
        of.read(&of, &data);
        return data;
    }

    // Module frames every periodUs, read by a task that runs every 20ms
    opticalflowData_t streamMsp(int frames, uint32_t periodUs, int32_t x, int32_t y)
    {
        opticalflowData_t data = {};
        const uint32_t startUs = fakeMicros;
        for (int sent = 0; sent < frames;) {
            fakeMicros += 20000;
            while (sent < frames && fakeMicros - startUs >= (sent + 1) * periodUs) {
                queueMspRange(1000);
                queueMspFlow(255, x, y);
                sent++;
            }
            data = readFlow();
        }
        return data;
    }
};

TEST_F(LidarMtTest, OpensOnePortForBothHalves)
{
    EXPECT_EQ(1, portOpens);
}

TEST_F(LidarMtTest, ReadsMicolink)
{
    fakeMicros += 20000;
    queueMicolink(1000, 50, -25, 255);
    const opticalflowData_t data = readFlow();

    EXPECT_TRUE(data.flowValid);
    EXPECT_TRUE(data.rangeValid);
    EXPECT_FLOAT_EQ(0.5f, data.flowRate.x);
    EXPECT_FLOAT_EQ(-0.25f, data.flowRate.y);
    EXPECT_EQ(100, data.quality);
    EXPECT_EQ(30000u, of.gyroDelayUs);
    EXPECT_EQ(100, rf.read(&rf));
    EXPECT_EQ(0u, heartbeats);
}

TEST_F(LidarMtTest, ReadsCapturedMspRange)
{
    queue(captured27mm);
    rf.update(&rf);
    EXPECT_EQ(2, rf.read(&rf));
    EXPECT_EQ(RANGEFINDER_NO_NEW_DATA, rf.read(&rf));

    queue(capturedNoRange);
    rf.update(&rf);
    EXPECT_EQ(RANGEFINDER_OUT_OF_RANGE, rf.read(&rf));

    // Past the 250cm of an MTF02
    queueMspRange(2600);
    rf.update(&rf);
    EXPECT_EQ(RANGEFINDER_OUT_OF_RANGE, rf.read(&rf));
}

TEST_F(LidarMtTest, SkipsCorruptAndUnknownMspFrames)
{
    std::vector<uint8_t> corrupt = captured27mm;
    corrupt[9] ^= 0x01;
    queue(corrupt);
    queue(capturedFcVariantRequest);
    queue(mspFrame(0x1234, std::vector<uint8_t>(40, 0)));
    queue(mspFrame(0x1F01, { 255 }));   // too short
    rf.update(&rf);
    EXPECT_EQ(RANGEFINDER_NO_NEW_DATA, rf.read(&rf));

    queue(captured27mm);
    rf.update(&rf);
    EXPECT_EQ(2, rf.read(&rf));
}

TEST_F(LidarMtTest, MspFlowRateUsesTheModulesFramePeriod)
{
    // Without a period there is no rate
    fakeMicros += 20000;
    queueMspRange(1000);
    queueMspFlow(255, 10, -5);
    EXPECT_FALSE(readFlow().flowValid);

    for (uint32_t periodUs : { 33500u, 20000u, 10000u }) {
        of.init(&of);
        const opticalflowData_t data = streamMsp(400, periodUs, 10, -5);
        const float expected = 10 / MSP_UNITS_PER_RAD / (periodUs * 1e-6f);

        EXPECT_TRUE(data.flowValid);
        EXPECT_TRUE(data.rangeValid);
        EXPECT_NEAR(expected, data.flowRate.x, expected * 0.03f);
        EXPECT_NEAR(-expected / 2, data.flowRate.y, expected * 0.03f);
        EXPECT_EQ(100, data.quality);
        EXPECT_EQ(59000u, of.gyroDelayUs);
    }
}

TEST_F(LidarMtTest, MspFlowNeedsQualityAndARecentRange)
{
    streamMsp(50, 20000, 10, 0);

    fakeMicros += 20000;
    queueMspRange(1000);
    queueMspFlow(0, 500, 500);
    EXPECT_FALSE(readFlow().flowValid);

    opticalflowData_t data = {};
    for (int i = 0; i < 6; i++) {
        fakeMicros += 20000;
        queueMspFlow(255, 10, 0);
        data = readFlow();
    }
    EXPECT_TRUE(data.flowValid);
    EXPECT_FALSE(data.rangeValid);
    EXPECT_EQ(OPTICALFLOW_OUT_OF_RANGE, data.quality);
}

TEST_F(LidarMtTest, StopsAskingAModuleThatOnlySpeaksMsp)
{
    // A module in AUTO may still change over, so it is asked at first
    streamMsp(50, 20000, 0, 0);
    EXPECT_GT(heartbeats, 40u);

    streamMsp(250, 20000, 0, 0);
    heartbeats = 0;
    streamMsp(50, 20000, 0, 0);
    EXPECT_EQ(0u, heartbeats);

    // Silence means it may have restarted
    fakeMicros += 1100000;
    readFlow();
    EXPECT_EQ(1u, heartbeats);
    streamMsp(10, 20000, 0, 0);
    EXPECT_GT(heartbeats, 5u);
}

TEST_F(LidarMtTest, ChangesFromMspToMicolinkWithoutMixingUnits)
{
    streamMsp(50, 20000, 1000, 1000);

    fakeMicros += 20000;
    queueMspFlow(255, 1000, 1000);
    queueMicolink(1000, 50, 0, 255);
    const opticalflowData_t data = readFlow();

    EXPECT_FLOAT_EQ(0.5f, data.flowRate.x);
    EXPECT_FLOAT_EQ(0.0f, data.flowRate.y);
    EXPECT_EQ(30000u, of.gyroDelayUs);
}
