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

extern "C" {
#include "platform.h"
#include "build/debug.h"
#include "pg/pg.h"
#include "pg/rx.h"
#include "drivers/serial.h"
#include "drivers/time.h"
#include "io/serial.h"
#include "rx/rx.h"
#include "rx/sbus.h"
#include "rx/sbus_channels.h"
#include "telemetry/telemetry.h"
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

bool telemetryCheckRxPortShared(serialPortIdentifier_e identifier, const SerialRXType serialrxProvider)
{
    UNUSED(identifier);
    UNUSED(serialrxProvider);

    return false;
}

serialPort_t *telemetrySharedPort = NULL;

rssiSource_e rssiSource;
int16_t debug[DEBUG16_VALUE_COUNT];
uint8_t debugMode;

uint32_t microseconds_stub_value = 0;
uint32_t microsISR(void)
{
    return microseconds_stub_value;
}

#define SERIAL_PORT_DUMMY_IDENTIFIER  (serialPortIdentifier_e)0x12

static serialPort_t serialTestInstance;

static serialReceiveCallbackPtr stub_serialRxCallback;
static void *stub_serialRxCallbackData;
static bool openSerial_called = false;

static uint32_t openedBaudrate = 0;
static portMode_e openedMode = MODE_RX;
static portOptions_e openedOptions = SERIAL_UNIDIR;

serialPort_t *openSerialPort(
    serialPortIdentifier_e identifier,
    serialPortFunction_e function,
    serialReceiveCallbackPtr callback,
    void *callbackData,
    uint32_t baudrate,
    portMode_e mode,
    portOptions_e options
)
{
    openSerial_called = true;
    stub_serialRxCallback = callback;
    stub_serialRxCallbackData = callbackData;
    openedBaudrate = baudrate;
    openedMode = mode;
    openedOptions = options;

    EXPECT_EQ(identifier, SERIAL_PORT_DUMMY_IDENTIFIER);
    EXPECT_EQ(function, FUNCTION_RX_SERIAL);
    EXPECT_FALSE(NULL == callback);
    EXPECT_FALSE(NULL == callbackData);

    return &serialTestInstance;
}

static void serialTestResetPort()
{
    openSerial_called = false;
    stub_serialRxCallback = NULL;
    stub_serialRxCallbackData = NULL;
    openedBaudrate = 0;
    openedMode = MODE_RX;
    openedOptions = SERIAL_UNIDIR;
}

// ---------------------------------------------------------------------------
// SBUS frame helpers
// ---------------------------------------------------------------------------

#define SBUS_FRAME_SIZE 25
#define SBUS_SYNC_BYTE  0x0F
#define SBUS_END_BYTE   0x00

// One byte period at 100k 8E2 as seen by the receiver ISR (~120us).
#define SBUS_BYTE_US      120
// One millisecond: well above the interbyte timeout (~600us) and matches the
// shortest inter-frame gap of fast-refresh receivers (~1000us).
#define SBUS_FRAME_GAP_US 1000

static void buildFrame(uint8_t frame[SBUS_FRAME_SIZE], const uint16_t channels[16], uint8_t flags)
{
    sbusChannels_t sbusChannels = {};
    sbusChannels.chan0 = channels[0];
    sbusChannels.chan1 = channels[1];
    sbusChannels.chan2 = channels[2];
    sbusChannels.chan3 = channels[3];
    sbusChannels.chan4 = channels[4];
    sbusChannels.chan5 = channels[5];
    sbusChannels.chan6 = channels[6];
    sbusChannels.chan7 = channels[7];
    sbusChannels.chan8 = channels[8];
    sbusChannels.chan9 = channels[9];
    sbusChannels.chan10 = channels[10];
    sbusChannels.chan11 = channels[11];
    sbusChannels.chan12 = channels[12];
    sbusChannels.chan13 = channels[13];
    sbusChannels.chan14 = channels[14];
    sbusChannels.chan15 = channels[15];
    sbusChannels.flags = flags;

    ASSERT_EQ(sizeof(sbusChannels), SBUS_FRAME_SIZE - 2);

    frame[0] = SBUS_SYNC_BYTE;
    memcpy(&frame[1], &sbusChannels, sizeof(sbusChannels));
    frame[SBUS_FRAME_SIZE - 1] = SBUS_END_BYTE;
}

static void defaultChannels(uint16_t channels[16])
{
    for (int i = 0; i < 16; i++) {
        channels[i] = 992; // maps to 1500us via 5 * value / 8 + 880
    }
}

class SbusRxInitUnitTest : public ::testing::Test
{
protected:
    virtual void SetUp()
    {
        serialTestResetPort();
    }
};

TEST_F(SbusRxInitUnitTest, Test_SbusRxNotEnabled)
{
    rxConfig_t initialRxConfig = {};
    initialRxConfig.rx_uart = SERIAL_PORT_NONE;
    rxRuntimeState_t rxRuntimeState = {};

    EXPECT_FALSE(sbusInit(&initialRxConfig, &rxRuntimeState));

    EXPECT_EQ(18, rxRuntimeState.channelCount);
    EXPECT_FALSE(NULL == rxRuntimeState.rcReadRawFn);
    EXPECT_FALSE(NULL == rxRuntimeState.rcFrameStatusFn);
    EXPECT_FALSE(NULL == rxRuntimeState.channelData);
    EXPECT_FALSE(NULL == rxRuntimeState.frameData);
    EXPECT_FALSE(openSerial_called);
}

TEST_F(SbusRxInitUnitTest, Test_SbusRxEnabled)
{
    rxConfig_t initialRxConfig = {};
    initialRxConfig.rx_uart = SERIAL_PORT_DUMMY_IDENTIFIER;
    initialRxConfig.midrc = 1500;
    rxRuntimeState_t rxRuntimeState = {};

    EXPECT_TRUE(sbusInit(&initialRxConfig, &rxRuntimeState));

    EXPECT_EQ(18, rxRuntimeState.channelCount);
    EXPECT_FALSE(NULL == rxRuntimeState.rcReadRawFn);
    EXPECT_FALSE(NULL == rxRuntimeState.rcFrameStatusFn);
    EXPECT_TRUE(openSerial_called);

    // Standard SBUS: 100000 baud, 8E2, inverted, not bidirectional.
    EXPECT_EQ(100000u, openedBaudrate);
    EXPECT_EQ(MODE_RX, openedMode);
    EXPECT_EQ(SERIAL_STOPBITS_2 | SERIAL_PARITY_EVEN | SERIAL_INVERTED, openedOptions);

    // No frame received yet.
    EXPECT_EQ(RX_FRAME_PENDING, rxRuntimeState.rcFrameStatusFn(&rxRuntimeState));

    // Channels are initialised to midrc, which reads back as 1500us.
    for (int i = 0; i < 16; i++) {
        EXPECT_FLOAT_EQ(1500.0f, rxRuntimeState.rcReadRawFn(&rxRuntimeState, i));
    }
}

TEST_F(SbusRxInitUnitTest, Test_SbusRxFastBaud)
{
    rxConfig_t initialRxConfig = {};
    initialRxConfig.rx_uart = SERIAL_PORT_DUMMY_IDENTIFIER;
    initialRxConfig.sbus_baud_fast = 1;
    rxRuntimeState_t rxRuntimeState = {};

    EXPECT_TRUE(sbusInit(&initialRxConfig, &rxRuntimeState));

    EXPECT_EQ(200000u, openedBaudrate);
    EXPECT_EQ(SERIAL_STOPBITS_2 | SERIAL_PARITY_EVEN | SERIAL_INVERTED, openedOptions);
}

TEST_F(SbusRxInitUnitTest, Test_SbusRxOptions)
{
    rxConfig_t initialRxConfig = {};
    initialRxConfig.rx_uart = SERIAL_PORT_DUMMY_IDENTIFIER;
    initialRxConfig.serialrx_inverted = 1;
    initialRxConfig.halfDuplex = 1;
    rxRuntimeState_t rxRuntimeState = {};

    EXPECT_TRUE(sbusInit(&initialRxConfig, &rxRuntimeState));

    EXPECT_EQ(SERIAL_STOPBITS_2 | SERIAL_PARITY_EVEN | SERIAL_NOT_INVERTED | SERIAL_BIDIR, openedOptions);
}

TEST_F(SbusRxInitUnitTest, Test_SbusRxRssiSource)
{
    rxConfig_t initialRxConfig = {};
    initialRxConfig.rx_uart = SERIAL_PORT_DUMMY_IDENTIFIER;
    initialRxConfig.rssi_src_frame_errors = 1;
    rxRuntimeState_t rxRuntimeState = {};

    rssiSource = RSSI_SOURCE_NONE;
    EXPECT_TRUE(sbusInit(&initialRxConfig, &rxRuntimeState));
    EXPECT_EQ(RSSI_SOURCE_FRAME_ERRORS, rssiSource);
    rssiSource = RSSI_SOURCE_NONE;
}

// ---------------------------------------------------------------------------
// Protocol tests
// ---------------------------------------------------------------------------

class SbusRxProtocolUnitTest : public ::testing::Test
{
protected:
    rxRuntimeState_t rxRuntimeState = {};
    rxConfig_t rxConfig = {};

    virtual void SetUp()
    {
        serialTestResetPort();
        microseconds_stub_value += 100000;

        rxConfig.rx_uart = SERIAL_PORT_DUMMY_IDENTIFIER;

        ASSERT_TRUE(sbusInit(&rxConfig, &rxRuntimeState));
        ASSERT_TRUE(stub_serialRxCallback != NULL);
        ASSERT_EQ(SBUS_FRAME_SIZE - 2, sizeof(sbusChannels_t));
    }

    // Advance time and hand one byte to the receiver ISR.
    virtual void sendByte(uint8_t byte, uint32_t advanceUs)
    {
        microseconds_stub_value += advanceUs;
        stub_serialRxCallback(byte, stub_serialRxCallbackData);
    }

    // Start a frame: leave an inter-frame gap, then send the sync byte.
    // Returns the timestamp at which the frame started.
    virtual timeUs_t beginFrame()
    {
        sendByte(SBUS_SYNC_BYTE, SBUS_FRAME_GAP_US);
        return microseconds_stub_value;
    }

    virtual void sendFramePayload(const uint8_t frame[SBUS_FRAME_SIZE])
    {
        for (int i = 1; i < SBUS_FRAME_SIZE; i++) {
            sendByte(frame[i], SBUS_BYTE_US);
        }
    }

    // Send a complete frame and return the status reported for it.
    virtual uint8_t sendFrame(const uint16_t channels[16], uint8_t flags, timeUs_t *frameStartUs = NULL)
    {
        uint8_t frame[SBUS_FRAME_SIZE];
        buildFrame(frame, channels, flags);

        const timeUs_t startAt = beginFrame();
        if (frameStartUs) {
            *frameStartUs = startAt;
        }
        sendFramePayload(frame);

        return rxRuntimeState.rcFrameStatusFn(&rxRuntimeState);
    }
};

TEST_F(SbusRxProtocolUnitTest, Test_OneFrameReceived)
{
    uint16_t channels[16] = {992, 173, 1812, 992, 992, 620, 992, 992,
                             992, 992, 992, 992, 992, 992, 992, 992};

    const timeUs_t startAt = beginFrame();
    uint8_t frame[SBUS_FRAME_SIZE];
    buildFrame(frame, channels, 0);
    sendFramePayload(frame);

    // A frame is reported complete exactly once.
    EXPECT_EQ(RX_FRAME_COMPLETE, rxRuntimeState.rcFrameStatusFn(&rxRuntimeState));
    EXPECT_EQ(RX_FRAME_PENDING, rxRuntimeState.rcFrameStatusFn(&rxRuntimeState));

    EXPECT_EQ(992, rxRuntimeState.channelData[0]);
    EXPECT_EQ(173, rxRuntimeState.channelData[1]);
    EXPECT_EQ(1812, rxRuntimeState.channelData[2]);
    EXPECT_EQ(620, rxRuntimeState.channelData[5]);

    // 5 * value / 8 + 880
    EXPECT_FLOAT_EQ(1500.0f, rxRuntimeState.rcReadRawFn(&rxRuntimeState, 0));
    EXPECT_FLOAT_EQ(988.125f, rxRuntimeState.rcReadRawFn(&rxRuntimeState, 1));
    EXPECT_FLOAT_EQ(2012.5f, rxRuntimeState.rcReadRawFn(&rxRuntimeState, 2));
    EXPECT_FLOAT_EQ(1267.5f, rxRuntimeState.rcReadRawFn(&rxRuntimeState, 5));

    // A good frame updates the timestamp used by the link watchdog.
    EXPECT_EQ(startAt, rxRuntimeState.lastRcFrameTimeUs);
}

TEST_F(SbusRxProtocolUnitTest, Test_AllChannelsDecodedFromWireBytes)
{
    // Channel i carries 173 + 109 * i, 11 bits per channel, LSB first.
    static const uint8_t frame[SBUS_FRAME_SIZE] = {
        SBUS_SYNC_BYTE,
        0xAD, 0xD0, 0xC8, 0x61, 0xE8, 0x13, 0x26, 0x67, 0xED, 0x0C, 0x75,
        0x15, 0x14, 0xE4, 0x3B, 0xB9, 0x9A, 0x5C, 0x1B, 0x8F, 0x1A, 0xE2,
        0x00, // flags
        SBUS_END_BYTE,
    };

    beginFrame();
    sendFramePayload(frame);

    EXPECT_EQ(RX_FRAME_COMPLETE, rxRuntimeState.rcFrameStatusFn(&rxRuntimeState));
    for (int i = 0; i < 16; i++) {
        EXPECT_EQ(173 + 109 * i, rxRuntimeState.channelData[i]);
    }
}

TEST_F(SbusRxProtocolUnitTest, Test_MultipleFramesReceived)
{
    uint16_t channels[16];
    defaultChannels(channels);

    const timeUs_t firstStart = beginFrame();
    uint8_t frame[SBUS_FRAME_SIZE];
    buildFrame(frame, channels, 0);
    sendFramePayload(frame);
    EXPECT_EQ(RX_FRAME_COMPLETE, rxRuntimeState.rcFrameStatusFn(&rxRuntimeState));
    EXPECT_EQ(firstStart, rxRuntimeState.lastRcFrameTimeUs);

    channels[0] = 173;
    channels[1] = 1812;
    timeUs_t secondStart = 0;
    EXPECT_EQ(RX_FRAME_COMPLETE, sendFrame(channels, 0, &secondStart));

    EXPECT_EQ(173, rxRuntimeState.channelData[0]);
    EXPECT_EQ(1812, rxRuntimeState.channelData[1]);
    EXPECT_GT(secondStart, firstStart);
    EXPECT_EQ(secondStart, rxRuntimeState.lastRcFrameTimeUs);
}

TEST_F(SbusRxProtocolUnitTest, Test_DigitalChannelsOff)
{
    // Channel 17 and 18 flags both clear.
    uint16_t channels[16];
    defaultChannels(channels);
    EXPECT_EQ(RX_FRAME_COMPLETE, sendFrame(channels, 0));

    EXPECT_EQ(173, rxRuntimeState.channelData[16]);
    EXPECT_EQ(173, rxRuntimeState.channelData[17]);
}

TEST_F(SbusRxProtocolUnitTest, Test_DigitalChannelsOn)
{
    // Channel 17 flag set.
    uint16_t channels[16];
    defaultChannels(channels);
    EXPECT_EQ(RX_FRAME_COMPLETE, sendFrame(channels, 1 << 0));
    EXPECT_EQ(1812, rxRuntimeState.channelData[16]);
    EXPECT_EQ(173, rxRuntimeState.channelData[17]);

    // Channel 18 flag set.
    EXPECT_EQ(RX_FRAME_COMPLETE, sendFrame(channels, 1 << 1));
    EXPECT_EQ(173, rxRuntimeState.channelData[16]);
    EXPECT_EQ(1812, rxRuntimeState.channelData[17]);

    // Both set.
    EXPECT_EQ(RX_FRAME_COMPLETE, sendFrame(channels, (1 << 0) | (1 << 1)));
    EXPECT_EQ(1812, rxRuntimeState.channelData[16]);
    EXPECT_EQ(1812, rxRuntimeState.channelData[17]);
}

TEST_F(SbusRxProtocolUnitTest, Test_FailsafeFlag)
{
    uint16_t channels[16];
    defaultChannels(channels);
    channels[0] = 620;

    timeUs_t goodStart = 0;
    ASSERT_EQ(RX_FRAME_COMPLETE, sendFrame(channels, 0, &goodStart));
    EXPECT_EQ(goodStart, rxRuntimeState.lastRcFrameTimeUs);

    // Failsafe frame carries valid channel data and reports failsafe.
    channels[0] = 1500;
    EXPECT_EQ(RX_FRAME_COMPLETE | RX_FRAME_FAILSAFE, sendFrame(channels, SBUS_FLAG_FAILSAFE_ACTIVE));
    EXPECT_EQ(RX_FRAME_PENDING, rxRuntimeState.rcFrameStatusFn(&rxRuntimeState));
    EXPECT_EQ(1500, rxRuntimeState.channelData[0]);

    // The failsafe frame must not refresh the good-frame timestamp.
    EXPECT_EQ(goodStart, rxRuntimeState.lastRcFrameTimeUs);
}

TEST_F(SbusRxProtocolUnitTest, Test_SignalLossFlag)
{
    uint16_t channels[16];
    defaultChannels(channels);

    timeUs_t goodStart = 0;
    ASSERT_EQ(RX_FRAME_COMPLETE, sendFrame(channels, 0, &goodStart));

    // Signal loss reports a dropped frame and must not refresh the timestamp.
    EXPECT_EQ(RX_FRAME_COMPLETE | RX_FRAME_DROPPED, sendFrame(channels, SBUS_FLAG_SIGNAL_LOSS));
    EXPECT_EQ(goodStart, rxRuntimeState.lastRcFrameTimeUs);
}

TEST_F(SbusRxProtocolUnitTest, Test_FailsafeTakesPrecedenceOverSignalLoss)
{
    uint16_t channels[16];
    defaultChannels(channels);

    EXPECT_EQ(RX_FRAME_COMPLETE | RX_FRAME_FAILSAFE,
              sendFrame(channels, SBUS_FLAG_FAILSAFE_ACTIVE | SBUS_FLAG_SIGNAL_LOSS));
}

TEST_F(SbusRxProtocolUnitTest, Test_StrayBytesBeforeFrameAreIgnored)
{
    uint16_t channels[16];
    defaultChannels(channels);
    channels[0] = 173;

    // Hunt for the sync byte: junk at position 0 is discarded.
    sendByte(0x00, SBUS_FRAME_GAP_US);
    sendByte(0xAA, SBUS_BYTE_US);
    sendByte(0xFF, SBUS_BYTE_US);

    // Send the sync byte within the interbyte timeout so the junk and the
    // sync byte share one hunting window.
    uint8_t frame[SBUS_FRAME_SIZE];
    buildFrame(frame, channels, 0);
    sendByte(SBUS_SYNC_BYTE, SBUS_BYTE_US);
    const timeUs_t startAt = microseconds_stub_value;
    sendFramePayload(frame);

    EXPECT_EQ(RX_FRAME_COMPLETE, rxRuntimeState.rcFrameStatusFn(&rxRuntimeState));
    EXPECT_EQ(173, rxRuntimeState.channelData[0]);
    EXPECT_EQ(startAt, rxRuntimeState.lastRcFrameTimeUs);
}

TEST_F(SbusRxProtocolUnitTest, Test_InterbyteTimeoutResyncs)
{
    uint16_t channels[16];
    defaultChannels(channels);
    channels[0] = 173;

    // Truncated frame: sync byte plus a few payload bytes.
    sendByte(SBUS_SYNC_BYTE, SBUS_FRAME_GAP_US);
    for (int i = 0; i < 5; i++) {
        sendByte(0x01, SBUS_BYTE_US);
    }
    EXPECT_EQ(RX_FRAME_PENDING, rxRuntimeState.rcFrameStatusFn(&rxRuntimeState));

    // A gap longer than the interbyte timeout drops back to hunting, so the
    // next frame is parsed from its sync byte.
    uint8_t frame[SBUS_FRAME_SIZE];
    buildFrame(frame, channels, 0);
    const timeUs_t startAt = beginFrame();
    sendFramePayload(frame);

    EXPECT_EQ(RX_FRAME_COMPLETE, rxRuntimeState.rcFrameStatusFn(&rxRuntimeState));
    EXPECT_EQ(173, rxRuntimeState.channelData[0]);
    EXPECT_EQ(startAt, rxRuntimeState.lastRcFrameTimeUs);
}

TEST_F(SbusRxProtocolUnitTest, Test_ShortInterbyteGapDoesNotResync)
{
    uint16_t channels[16];
    defaultChannels(channels);
    channels[0] = 1812;

    uint8_t frame[SBUS_FRAME_SIZE];
    buildFrame(frame, channels, 0);

    // Keep every byte-to-byte gap inside one frame well below the timeout.
    sendByte(frame[0], SBUS_FRAME_GAP_US);
    for (int i = 1; i < SBUS_FRAME_SIZE; i++) {
        sendByte(frame[i], 500);
    }

    EXPECT_EQ(RX_FRAME_COMPLETE, rxRuntimeState.rcFrameStatusFn(&rxRuntimeState));
    EXPECT_EQ(1812, rxRuntimeState.channelData[0]);
}

TEST_F(SbusRxProtocolUnitTest, Test_TruncatedFrameDoesNotComplete)
{
    uint16_t channels[16];
    defaultChannels(channels);

    uint8_t frame[SBUS_FRAME_SIZE];
    buildFrame(frame, channels, 0);

    sendByte(frame[0], SBUS_FRAME_GAP_US);
    for (int i = 1; i < SBUS_FRAME_SIZE - 1; i++) {
        sendByte(frame[i], SBUS_BYTE_US);
    }

    // One byte short: no frame is reported.
    EXPECT_EQ(RX_FRAME_PENDING, rxRuntimeState.rcFrameStatusFn(&rxRuntimeState));
    EXPECT_EQ(RX_FRAME_PENDING, rxRuntimeState.rcFrameStatusFn(&rxRuntimeState));
}
