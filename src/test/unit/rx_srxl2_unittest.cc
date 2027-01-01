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

#include "common/crc.h"

#include "drivers/serial.h"

#include "io/serial.h"

#include "pg/rx.h"

#include "rx/rx.h"
#include "rx/srxl2.h"
#include "rx/srxl2_types.h"

rssiSource_e rssiSource;
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

namespace {

const int testChannelCount = 4;
const uint16_t firstChannelValue = 0x1110;
const uint16_t secondChannelValue = 0xEEE0;
const uint16_t thirdChannelValue = 0x7770;

typedef struct __attribute__((packed)) {
    Srxl2Header header;
    Srxl2ControlDataSubHeader control;
    Srxl2ChannelDataHeader channelHeader;
    uint16_t channels[testChannelCount];
    uint8_t crc[2];
} channelFrame_t;

serialPort_t testSerialPort;
serialReceiveCallbackPtr receiveCallback;
serialIdleCallbackPtr idleCallback;
timeUs_t nowUs;
const channelFrame_t *frameAfterCrc;
const channelFrame_t *frameDuringDecode;
bool byteDuringDecode;

uint16_t crc16(const void *data, uint32_t length)
{
    const uint8_t *p = static_cast<const uint8_t *>(data);
    uint16_t crc = 0;
    while (length--) {
        crc ^= *p++ << 8;
        for (int i = 0; i < 8; i++) {
            crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
        }
    }
    return crc;
}

channelFrame_t buildFrame(uint16_t channelValue)
{
    channelFrame_t frame = {};
    frame.header.id = 0xA6;
    frame.header.packetType = ControlData;
    frame.header.length = sizeof(frame);
    frame.control.command = ChannelData;
    frame.channelHeader.rssi = 50;
    frame.channelHeader.channelMask.u32 = (1 << testChannelCount) - 1;
    for (int i = 0; i < testChannelCount; i++) {
        frame.channels[i] = channelValue;
    }
    const uint16_t crc = crc16(&frame, sizeof(frame) - sizeof(frame.crc));
    frame.crc[0] = crc >> 8;
    frame.crc[1] = crc & 0xFF;
    return frame;
}

void receiveFrame(const channelFrame_t &frame)
{
    const uint8_t *bytes = reinterpret_cast<const uint8_t *>(&frame);
    nowUs += 2000;
    for (size_t i = 0; i < sizeof(frame); i++) {
        receiveCallback(bytes[i], NULL);
    }
    nowUs += 100;
    idleCallback();
}

void receivePending(const channelFrame_t **pending)
{
    const channelFrame_t *frame = *pending;
    *pending = nullptr;
    if (frame) {
        receiveFrame(*frame);
    }
}

class Srxl2Test : public ::testing::Test {
protected:
    rxRuntimeState_t rxRuntimeState = {};
    channelFrame_t first;
    channelFrame_t second;
    channelFrame_t third;

    void SetUp() override
    {
        frameAfterCrc = nullptr;
        frameDuringDecode = nullptr;
        byteDuringDecode = false;
        first = buildFrame(firstChannelValue);
        second = buildFrame(secondChannelValue);
        third = buildFrame(thirdChannelValue);

        rxConfig_t rxConfig = {};
        rxConfig.rx_uart = SERIAL_PORT_USART1;
        ASSERT_TRUE(srxl2RxInit(&rxConfig, &rxRuntimeState));
        frameStatus();
        idleCallback();
    }

    uint8_t frameStatus()
    {
        return rxRuntimeState.rcFrameStatusFn(&rxRuntimeState);
    }

    void expectChannels(uint16_t channelValue)
    {
        for (int i = 0; i < testChannelCount; i++) {
            EXPECT_EQ(channelValue, rxRuntimeState.channelData[i]);
        }
    }
};

TEST_F(Srxl2Test, ValidFrameIsDecoded)
{
    receiveFrame(first);
    const timeUs_t frameEndAtUs = nowUs;
    nowUs += 100;

    EXPECT_EQ(RX_FRAME_COMPLETE, frameStatus());
    EXPECT_EQ(frameEndAtUs, rxRuntimeState.lastRcFrameTimeUs);
    expectChannels(firstChannelValue);
    EXPECT_EQ(RX_FRAME_PENDING, frameStatus());
}

TEST_F(Srxl2Test, CorruptFrameReceivedAfterCrcCheckIsNotUsed)
{
    second.channels[0] ^= 0xFF;
    receiveFrame(first);
    const timeUs_t firstFrameEndAtUs = nowUs;
    frameAfterCrc = &second;

    EXPECT_EQ(RX_FRAME_COMPLETE, frameStatus());
    EXPECT_EQ(nullptr, frameAfterCrc);
    EXPECT_EQ(firstFrameEndAtUs, rxRuntimeState.lastRcFrameTimeUs);
    expectChannels(firstChannelValue);

    EXPECT_EQ(RX_FRAME_DROPPED, frameStatus());
    expectChannels(firstChannelValue);
}

TEST_F(Srxl2Test, FrameReceivedDuringDecodeIsNotLost)
{
    receiveFrame(first);
    frameDuringDecode = &second;

    EXPECT_EQ(RX_FRAME_COMPLETE, frameStatus());
    EXPECT_EQ(nullptr, frameDuringDecode);
    expectChannels(firstChannelValue);

    EXPECT_EQ(RX_FRAME_COMPLETE, frameStatus());
    expectChannels(secondChannelValue);
}

TEST_F(Srxl2Test, FrameReceivedDuringDecodeDoesNotBlockTheNextFrame)
{
    receiveFrame(first);
    frameDuringDecode = &second;
    EXPECT_EQ(RX_FRAME_COMPLETE, frameStatus());
    frameStatus();

    receiveFrame(third);
    EXPECT_EQ(RX_FRAME_COMPLETE, frameStatus());
    expectChannels(thirdChannelValue);
}

TEST_F(Srxl2Test, ByteIgnoredDuringDecodeDoesNotDropValidFrame)
{
    receiveFrame(first);
    receiveFrame(second);
    byteDuringDecode = true;

    EXPECT_EQ(RX_FRAME_COMPLETE, frameStatus());
    EXPECT_FALSE(byteDuringDecode);
    expectChannels(secondChannelValue);
}

} // namespace

// STUBS

extern "C" {

uint16_t crc16_ccitt_update(uint16_t, const void *data, uint32_t length)
{
    const uint16_t crc = crc16(data, length);
    receivePending(&frameAfterCrc);
    return crc;
}

void setRssi(uint16_t, rssiSource_e)
{
    receivePending(&frameDuringDecode);
    if (byteDuringDecode) {
        byteDuringDecode = false;
        receiveCallback(0, NULL);
    }
}
void setRssiDirect(uint16_t, rssiSource_e) {}

uint32_t micros(void) { return nowUs; }
uint32_t microsISR(void) { return nowUs; }

serialPort_t *openSerialPort(serialPortIdentifier_e, serialPortFunction_e, serialReceiveCallbackPtr callback, void *, uint32_t, portMode_e, portOptions_e)
{
    receiveCallback = callback;
    return &testSerialPort;
}
void serialSetIdleCallback(serialPort_t *, serialIdleCallbackPtr callback) { idleCallback = callback; }
void serialSetBaudRate(serialPort_t *, uint32_t) {}
uint32_t serialGetBaudRate(serialPort_t *) { return 115200; }
void serialWriteBuf(serialPort_t *, const uint8_t *, int) {}

} // extern "C"
