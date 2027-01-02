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
#include <stdbool.h>
#include <string.h>

extern "C" {
#include "platform.h"

#include "build/debug.h"

#include "common/crc.h"

#include "drivers/serial.h"

#include "io/serial.h"

#include "pg/rx.h"

#include "rx/rx.h"
#include "rx/ghst.h"

#include "telemetry/ghst.h"

void ghstDataReceive(uint16_t c, void *data);
extern uint16_t ghstChannelData[GHST_MAX_NUM_CHANNELS];

rssiSource_e rssiSource;
linkQualitySource_e linkQualitySource;
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

namespace {

const uint16_t firstChannelValue = 0x111;
const uint16_t secondChannelValue = 0xEEE;

serialPort_t testSerialPort;
timeUs_t nowUs;
const ghstFrame_t *frameDuringCrc;
const ghstFrame_t *frameDuringDecode;

ghstFrame_t buildFrame(uint16_t channelValue)
{
    ghstFrame_t frame = {};
    frame.frame.addr = GHST_ADDR_FC;
    frame.frame.len = GHST_PAYLOAD_SIZE + GHST_FRAME_LENGTH_TYPE + GHST_FRAME_LENGTH_CRC;
    frame.frame.type = GHST_UL_RC_CHANS_HS4_12_RSSI;

    ghstPayloadPulsesRssi_t payload = {};
    payload.ch1to4.ch1 = channelValue;
    payload.ch1to4.ch2 = channelValue;
    payload.ch1to4.ch3 = channelValue;
    payload.ch1to4.ch4 = channelValue;
    payload.rfProtocol = GHST_RF_PROTOCOL_NORMAL;
    memcpy(frame.frame.payload, &payload, sizeof(payload));

    uint8_t crc = crc8_dvb_s2(0, frame.frame.type);
    for (int i = 0; i < GHST_PAYLOAD_SIZE; i++) {
        crc = crc8_dvb_s2(crc, frame.frame.payload[i]);
    }
    frame.frame.payload[GHST_PAYLOAD_SIZE] = crc;
    return frame;
}

void receiveFrame(const ghstFrame_t &frame)
{
    nowUs += 2000;
    for (size_t i = 0; i < sizeof(frame.bytes); i++) {
        ghstDataReceive(frame.bytes[i], NULL);
    }
}

void receivePending(const ghstFrame_t **pending)
{
    const ghstFrame_t *frame = *pending;
    *pending = nullptr;
    if (frame) {
        receiveFrame(*frame);
    }
}

class GhstTest : public ::testing::Test {
protected:
    const uint8_t frameValid = RX_FRAME_COMPLETE | RX_FRAME_PROCESSING_REQUIRED;
    rxRuntimeState_t rxRuntimeState = {};
    ghstFrame_t first;
    ghstFrame_t second;

    void SetUp() override
    {
        frameDuringCrc = nullptr;
        frameDuringDecode = nullptr;
        first = buildFrame(firstChannelValue);
        second = buildFrame(secondChannelValue);

        rxConfig_t rxConfig = {};
        rxConfig.rx_uart = SERIAL_PORT_USART1;
        ASSERT_TRUE(ghstRxInit(&rxConfig, &rxRuntimeState));
    }

    void corrupt(ghstFrame_t *frame)
    {
        frame->frame.payload[0] ^= 0xFF;
    }

    uint8_t frameStatus()
    {
        return rxRuntimeState.rcFrameStatusFn(&rxRuntimeState);
    }

    void processFrame()
    {
        rxRuntimeState.rcProcessFrameFn(&rxRuntimeState);
    }

    void expectChannels(uint16_t channelValue)
    {
        for (int i = 0; i < 4; i++) {
            EXPECT_EQ(channelValue, ghstChannelData[i]);
        }
    }
};

TEST_F(GhstTest, ValidFrameIsDecoded)
{
    receiveFrame(first);
    const timeUs_t frameEndAtUs = nowUs;
    nowUs += 100;

    EXPECT_EQ(frameValid, frameStatus());
    EXPECT_EQ(frameEndAtUs, rxRuntimeState.lastRcFrameTimeUs);
    processFrame();
    expectChannels(firstChannelValue);
    EXPECT_EQ(RX_FRAME_PENDING, frameStatus());
}

TEST_F(GhstTest, CorruptFrameReceivedBeforeDecodeIsNotUsed)
{
    receiveFrame(first);
    EXPECT_EQ(frameValid, frameStatus());

    corrupt(&second);
    receiveFrame(second);
    processFrame();
    expectChannels(firstChannelValue);

    EXPECT_EQ(RX_FRAME_DROPPED, frameStatus());
    processFrame();
    expectChannels(firstChannelValue);
}

TEST_F(GhstTest, CorruptFrameCheckedBeforeDecodeDoesNotReplaceValidFrame)
{
    receiveFrame(first);
    EXPECT_EQ(frameValid, frameStatus());

    corrupt(&second);
    receiveFrame(second);
    EXPECT_EQ(RX_FRAME_DROPPED, frameStatus());

    processFrame();
    expectChannels(firstChannelValue);
}

TEST_F(GhstTest, FrameReceivedDuringCrcCheckIsNotMixedOrLost)
{
    receiveFrame(first);
    const timeUs_t firstFrameEndAtUs = nowUs;
    frameDuringCrc = &second;

    EXPECT_EQ(frameValid, frameStatus());
    EXPECT_EQ(nullptr, frameDuringCrc);
    EXPECT_EQ(firstFrameEndAtUs, rxRuntimeState.lastRcFrameTimeUs);
    processFrame();
    expectChannels(firstChannelValue);

    EXPECT_EQ(frameValid, frameStatus());
    processFrame();
    expectChannels(secondChannelValue);
}

TEST_F(GhstTest, FrameReceivedDuringDecodeIsNotMixedOrLost)
{
    receiveFrame(first);
    EXPECT_EQ(frameValid, frameStatus());
    frameDuringDecode = &second;

    processFrame();
    EXPECT_EQ(nullptr, frameDuringDecode);
    expectChannels(firstChannelValue);

    EXPECT_EQ(frameValid, frameStatus());
    processFrame();
    expectChannels(secondChannelValue);
}

} // namespace

// STUBS

extern "C" {

int16_t debug[DEBUG16_VALUE_COUNT];
uint8_t debugMode;

uint8_t crc8_calc(uint8_t crc, unsigned char a, uint8_t poly)
{
    receivePending(&frameDuringCrc);

    crc ^= a;
    for (int i = 0; i < 8; i++) {
        crc = (crc & 0x80) ? (crc << 1) ^ poly : crc << 1;
    }
    return crc;
}

void setGhstTelemetryState(bool) { receivePending(&frameDuringDecode); }
bool checkGhstTelemetryState(void) { return false; }

uint32_t micros(void) { return nowUs; }
uint32_t microsISR(void) { return nowUs; }

serialPort_t *openSerialPort(serialPortIdentifier_e, serialPortFunction_e, serialReceiveCallbackPtr, void *, uint32_t, portMode_e, portOptions_e) { return &testSerialPort; }
void serialSetIdleCallback(serialPort_t *, serialIdleCallbackPtr) {}
void serialWriteBuf(serialPort_t *, const uint8_t *, int) {}

void setRssi(uint16_t, rssiSource_e) {}
void setRssiDbm(int16_t, rssiSource_e) {}
void setLinkQualityDirect(uint16_t) {}

bool handleMspFrame(uint8_t *const, uint8_t const, uint8_t *const) { return false; }
void ghstScheduleMspResponse(void) {}

} // extern "C"
