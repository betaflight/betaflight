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

#include <functional>
#include <vector>

extern "C" {
    #include "platform.h"

    #include "telemetry/mavlink_lib.h"

    #include "build/debug.h"
    #include "fc/rc_controls.h"
    #include "fc/runtime_config.h"
    #include "io/serial.h"
    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "pg/mavlink_gcs.h"
    #include "pg/rx.h"
    #include "rx/rx.h"
    #include "rx/mavlink.h"
    #include "telemetry/telemetry.h"

    PG_REGISTER(telemetryConfig_t, telemetryConfig, PG_TELEMETRY_CONFIG, 0);
    PG_REGISTER(mavlinkGcsConfig_t, mavlinkGcsConfig, PG_MAVLINK_GCS_CONFIG, 0);

    int16_t debug[DEBUG16_VALUE_COUNT];
    uint8_t debugMode;

    const uint32_t baudRates[BAUD_COUNT] = {
        0, 9600, 19200, 38400, 57600, 115200, 230400, 250000,
        400000, 460800, 500000, 921600, 1000000, 1500000, 2000000, 2470000
    };

    static uint32_t fakeMicros;
    uint32_t micros(void) { return fakeMicros; }
    uint32_t millis(void) { return fakeMicros / 1000; }

    uint8_t armingFlags;
    uint16_t flightModeFlags;
    static bool throttleRaised;
    bool wasThrottleRaised(void) { return throttleRaised; }
    static bool takingOff;
    bool flightPlanNavIsTakingOff(void) { return takingOff; }

    static uint32_t gcsSysid;
    static bool gcsFresh;
    bool mavlinkGcsIsFresh(timeMs_t) { return gcsFresh; }
    static timeMs_t gcsLastSeenMs;
    timeMs_t mavlinkGcsLastSeenMs(void) { return gcsLastSeenMs; }
    static bool gcsLossActive;
    bool failsafeGcsLossActive(void) { return gcsLossActive; }
    bool mavlinkIsGcsSysid(uint32_t sysid) { return gcsSysid != 0 && sysid == gcsSysid; }
    static int radioStatusReports;
    static uint8_t lastTxbuf;
    void mavlinkRxPortRadioStatus(uint8_t txbuf) { radioStatusReports++; lastTxbuf = txbuf; }

    extern const rxConfig_t *mavlinkRxConfig;

    serialPort_t *telemetrySharedPort;
    static uint8_t telemetryBaud;
    uint8_t telemetryProviderBaud(uint8_t, serialPortIdentifier_e) { return telemetryBaud; }

    rssiSource_e rssiSource;
    linkQualitySource_e linkQualitySource;
    static uint16_t lastRssi;
    static rssiSource_e lastRssiSource;
    static uint16_t lastLinkQuality;
    void setRssi(uint16_t value, rssiSource_e source) { lastRssi = value; lastRssiSource = source; }
    void setRssiDbm(int16_t, rssiSource_e) {}
    void setRsnr(int16_t) {}
    void setLinkQualityDirect(uint16_t value) { lastLinkQuality = value; }

    static std::function<void()> interruptDuringChannelCopy;
    static bool interruptPending;
    void *interruptibleMemcpy(void *dst, const void *src, size_t size)
    {
        const size_t channelsSize = 18 * sizeof(uint16_t);
        const size_t sizeBeforeInterrupt = 2 * sizeof(uint16_t);
        if (!interruptDuringChannelCopy || interruptPending || size != channelsSize) {
            return memcpy(dst, src, size);
        }
        memcpy(dst, src, sizeBeforeInterrupt);
        interruptPending = true;
        if (atomic_BASEPRI == 0) {
            interruptDuringChannelCopy();
            interruptDuringChannelCopy = nullptr;
        }
        memcpy((uint8_t *)dst + sizeBeforeInterrupt, (const uint8_t *)src + sizeBeforeInterrupt, size - sizeBeforeInterrupt);
        return dst;
    }

    static serialPort_t testPort;
    static serialReceiveCallbackPtr rxCallback;
    static void *rxCallbackData;
    static uint32_t openedBaud;
    static portMode_e openedMode;
    serialPort_t *openSerialPort(serialPortIdentifier_e, serialPortFunction_e, serialReceiveCallbackPtr callback,
        void *callbackData, uint32_t baudrate, portMode_e mode, portOptions_e)
    {
        rxCallback = callback;
        rxCallbackData = callbackData;
        openedBaud = baudrate;
        openedMode = mode;
        return &testPort;
    }
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

#define RADIO_SYS 255
#define RADIO_COMP MAV_COMP_ID_TELEMETRY_RADIO
#define FC_SYS 1
#define MIDRC 1500
#define GCS_SYS 255
#define GCS_COMP MAV_COMP_ID_MISSIONPLANNER

class MavlinkRxTest : public ::testing::Test {
protected:
    rxConfig_t rxConfig;
    rxRuntimeState_t rxRuntimeState;

    timeMs_t rxTimeMs = 0;

    void SetUp() override
    {
        memset(&rxConfig, 0, sizeof(rxConfig));
        memset(&rxRuntimeState, 0, sizeof(rxRuntimeState));
        rxConfig.midrc = MIDRC;
        rxConfig.rx_uart = SERIAL_PORT_USART1;
        for (int i = 0; i < RX_MAPPABLE_CHANNEL_COUNT; i++) {
            rxConfig.rcmap[i] = i;
        }
        armingFlags = 0;
        flightModeFlags = 0;
        throttleRaised = false;
        takingOff = false;
        gcsSysid = GCS_SYS;
        gcsFresh = false;
        gcsLastSeenMs = 0;
        mavlinkGcsConfigMutable()->fcSysid = FC_SYS;
        gcsLossActive = false;
        mavlinkGcsConfigMutable()->failsafeAction = MAVLINK_GCS_FS_ACTION_AUTO_LAND;

        fakeMicros = 1000;
        telemetryBaud = BAUD_AUTO;
        telemetrySharedPort = NULL;
        rssiSource = RSSI_SOURCE_NONE;
        linkQualitySource = LQ_SOURCE_NONE;
        lastRssi = 0;
        lastLinkQuality = 0;
        rxCallback = NULL;
        radioStatusReports = 0;
        lastTxbuf = 0;
        interruptDuringChannelCopy = nullptr;
        interruptPending = false;

        mavlink_message_t drained;
        while (mavlinkGetNextQueueMessage(&drained, &rxTimeMs)) {
        }

        ASSERT_TRUE(mavlinkRxInit(&rxConfig, &rxRuntimeState));
        ASSERT_NE(rxCallback, nullptr);
    }

    void feed(const mavlink_message_t *msg)
    {
        uint8_t buf[MAVLINK_MAX_PACKET_LEN];
        const uint16_t len = mavlink_msg_to_send_buffer(buf, msg);
        for (uint16_t i = 0; i < len; i++) {
            rxCallback(buf[i], rxCallbackData);
        }
    }

    void sendOverride(const uint16_t ch[18])
    {
        mavlink_message_t msg;
        mavlink_msg_rc_channels_override_pack_chan(RADIO_SYS, RADIO_COMP, MAVLINK_COMM_1, &msg, FC_SYS, 0,
            ch[0], ch[1], ch[2], ch[3], ch[4], ch[5], ch[6], ch[7], ch[8],
            ch[9], ch[10], ch[11], ch[12], ch[13], ch[14], ch[15], ch[16], ch[17]);
        feed(&msg);
    }

    void sendRadioStatus(uint8_t rssi, uint8_t remrssi, uint8_t txbuf)
    {
        mavlink_message_t msg;
        mavlink_msg_radio_status_pack_chan(RADIO_SYS, RADIO_COMP, MAVLINK_COMM_1, &msg,
            rssi, remrssi, txbuf, 0, 0, 0, 0);
        feed(&msg);
    }

    void sendHeartbeat(uint8_t sysid)
    {
        mavlink_message_t msg;
        mavlink_msg_heartbeat_pack_chan(sysid, MAV_COMP_ID_MISSIONPLANNER, MAVLINK_COMM_1, &msg,
            MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
        feed(&msg);
    }

    float readChannel(uint8_t channel)
    {
        return rxRuntimeState.rcReadRawFn(&rxRuntimeState, channel);
    }

    uint8_t frame()
    {
        return rxRuntimeState.rcFrameStatusFn(&rxRuntimeState);
    }

    void sendManual(int16_t x, int16_t y, int16_t z, int16_t r, uint8_t extensions = 0,
        int16_t aux1 = 0, int16_t aux3 = 0, uint32_t sysid = GCS_SYS, uint8_t target = FC_SYS)
    {
        mavlink_message_t msg;
        mavlink_msg_manual_control_pack_chan(sysid, GCS_COMP, MAVLINK_COMM_1, &msg, target,
            x, y, z, r, 0, 0, extensions, 0, 0, aux1, 0, aux3, 0, 0, 0);
        feed(&msg);
    }

    void sendOverrideAll(uint16_t value)
    {
        uint16_t ch[18];
        for (int i = 0; i < 18; i++) {
            ch[i] = value;
        }
        sendOverride(ch);
    }

    void expectAllChannels(uint16_t value)
    {
        for (uint8_t i = 0; i < 18; i++) {
            EXPECT_EQ(readChannel(i), value) << "channel " << (int)i;
        }
    }

    void runMaskedInterrupt()
    {
        ASSERT_TRUE(interruptPending);
        if (interruptDuringChannelCopy) {
            interruptDuringChannelCopy();
            interruptDuringChannelCopy = nullptr;
        }
    }

    void advanceUs(uint32_t us)
    {
        fakeMicros += us;
    }

    void gcsHeartbeat()
    {
        gcsFresh = true;
        gcsLastSeenMs = millis();
    }

    void flyOnGcsInPosHold()
    {
        gcsHeartbeat();
        armingFlags = ARMED;
        throttleRaised = true;
        flightModeFlags = POS_HOLD_MODE;
        ASSERT_EQ(frame(), RX_FRAME_COMPLETE);
        advanceUs(1000000);
        gcsHeartbeat();
        ASSERT_EQ(frame(), RX_FRAME_COMPLETE);
    }
};

TEST_F(MavlinkRxTest, InitCentresAllEighteenChannels)
{
    EXPECT_EQ(rxRuntimeState.channelCount, 18);
    for (uint8_t i = 0; i < 18; i++) {
        EXPECT_EQ(readChannel(i), MIDRC) << "channel " << (int)i;
    }
    EXPECT_EQ(rxRuntimeState.rcFrameStatusFn(&rxRuntimeState), RX_FRAME_PENDING);
}

TEST_F(MavlinkRxTest, InitOpensRxTxPortAtElrsDefaultBaud)
{
    EXPECT_EQ(openedBaud, 460800u);
    EXPECT_EQ(openedMode, MODE_RXTX);
    EXPECT_EQ(telemetrySharedPort, &testPort);
    EXPECT_EQ(rssiSource, RSSI_SOURCE_RX_PROTOCOL_MAVLINK);
    EXPECT_EQ(linkQualitySource, LQ_SOURCE_RX_PROTOCOL_MAVLINK);
}

TEST_F(MavlinkRxTest, InitUsesTelemetryProviderBaudOnSharedPort)
{
    telemetryBaud = BAUD_115200;
    ASSERT_TRUE(mavlinkRxInit(&rxConfig, &rxRuntimeState));
    EXPECT_EQ(openedBaud, 115200u);
}

TEST_F(MavlinkRxTest, InitFailsWithoutPort)
{
    rxConfig.rx_uart = SERIAL_PORT_NONE;
    EXPECT_FALSE(mavlinkRxInit(&rxConfig, &rxRuntimeState));
}

TEST_F(MavlinkRxTest, OverrideMapsAllEighteenChannelsInOrder)
{
    uint16_t ch[18];
    for (int i = 0; i < 18; i++) {
        ch[i] = 1001 + i;
    }
    sendOverride(ch);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);

    for (uint8_t i = 0; i < 18; i++) {
        EXPECT_EQ(readChannel(i), 1001 + i) << "channel " << (int)i;
    }
}

TEST_F(MavlinkRxTest, OverrideIgnoredValuesHoldLastValue)
{
    uint16_t ch[18];
    for (int i = 0; i < 18; i++) {
        ch[i] = 1200;
    }
    sendOverride(ch);

    ch[0] = 0;
    ch[8] = UINT16_MAX;
    ch[17] = 0;
    ch[1] = 1800;
    sendOverride(ch);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);

    EXPECT_EQ(readChannel(0), 1200);
    EXPECT_EQ(readChannel(8), 1200);
    EXPECT_EQ(readChannel(17), 1200);
    EXPECT_EQ(readChannel(1), 1800);
}

TEST_F(MavlinkRxTest, OverrideCompletesOneFrameAndStampsTime)
{
    uint16_t ch[18] = { 1500 };
    fakeMicros = 123456;
    sendOverride(ch);
    advanceUs(100);

    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
    EXPECT_EQ(rxRuntimeState.lastRcFrameTimeUs, 123456u);
    EXPECT_EQ(frame(), RX_FRAME_PENDING);
}

TEST_F(MavlinkRxTest, OverrideAndRadioStatusAreNotQueued)
{
    uint16_t ch[18] = { 1500 };
    sendOverride(ch);
    sendRadioStatus(200, 60, 80);

    mavlink_message_t msg;
    EXPECT_FALSE(mavlinkGetNextQueueMessage(&msg, &rxTimeMs));
}

TEST_F(MavlinkRxTest, RadioStatusTxBufGoesToTelemetry)
{
    sendRadioStatus(200, 60, 80);
    EXPECT_EQ(radioStatusReports, 1);
    EXPECT_EQ(lastTxbuf, 80);

    sendRadioStatus(200, 60, 35);
    EXPECT_EQ(radioStatusReports, 2);
    EXPECT_EQ(lastTxbuf, 35);
}

TEST_F(MavlinkRxTest, RadioStatusReportsRssiAndLinkQuality)
{
    sendRadioStatus(255, 0, 80);
    EXPECT_EQ(lastRssiSource, RSSI_SOURCE_RX_PROTOCOL_MAVLINK);
    EXPECT_EQ(lastRssi, RSSI_MAX_VALUE);
    EXPECT_EQ(lastLinkQuality, 100);

    sendRadioStatus(0, 130, 80);
    EXPECT_EQ(lastRssi, 0);
    EXPECT_EQ(lastLinkQuality, 0);
}

TEST_F(MavlinkRxTest, OtherMessagesQueueInOrder)
{
    sendHeartbeat(250);
    sendHeartbeat(251);

    mavlink_message_t msg;
    ASSERT_TRUE(mavlinkGetNextQueueMessage(&msg, &rxTimeMs));
    EXPECT_EQ(msg.msgid, MAVLINK_MSG_ID_HEARTBEAT);
    EXPECT_EQ(msg.sysid, 250);
    ASSERT_TRUE(mavlinkGetNextQueueMessage(&msg, &rxTimeMs));
    EXPECT_EQ(msg.sysid, 251);
    EXPECT_FALSE(mavlinkGetNextQueueMessage(&msg, &rxTimeMs));
}

TEST_F(MavlinkRxTest, QueuedMessagesKeepTheirArrivalTime)
{
    sendHeartbeat(250);
    const timeMs_t firstMs = millis();
    advanceUs(50000);
    sendHeartbeat(251);
    const timeMs_t secondMs = millis();
    advanceUs(100000);

    mavlink_message_t msg;
    ASSERT_TRUE(mavlinkGetNextQueueMessage(&msg, &rxTimeMs));
    EXPECT_EQ(rxTimeMs, firstMs);
    ASSERT_TRUE(mavlinkGetNextQueueMessage(&msg, &rxTimeMs));
    EXPECT_EQ(rxTimeMs, secondMs);
}

TEST_F(MavlinkRxTest, FullQueueDropsNewestMessages)
{
    for (int i = 0; i < MAVLINK_RX_QUEUE_SIZE + 4; i++) {
        sendHeartbeat(100 + i);
    }

    mavlink_message_t msg;
    int count = 0;
    while (mavlinkGetNextQueueMessage(&msg, &rxTimeMs)) {
        EXPECT_EQ(msg.sysid, 100 + count);
        count++;
    }
    EXPECT_EQ(count, MAVLINK_RX_QUEUE_SIZE - 1);
}

TEST_F(MavlinkRxTest, OverrideReleaseValueHoldsLastValue)
{
    uint16_t ch[18];
    for (int i = 0; i < 18; i++) {
        ch[i] = 1200;
    }
    sendOverride(ch);
    ch[2] = UINT16_MAX - 1;
    ch[9] = UINT16_MAX - 1;
    sendOverride(ch);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);

    EXPECT_EQ(readChannel(2), 1200);
    EXPECT_EQ(readChannel(9), 1200);
}

TEST_F(MavlinkRxTest, ManualControlMapsSticks)
{
    sendManual(500, -1000, 250, 1000);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);

    EXPECT_EQ(readChannel(ROLL), 1000);
    EXPECT_EQ(readChannel(PITCH), 1750);
    EXPECT_EQ(readChannel(YAW), 2000);
    EXPECT_EQ(readChannel(THROTTLE), 1250);
    for (uint8_t i = AUX1; i < 18; i++) {
        EXPECT_EQ(readChannel(i), PWM_RANGE_MIN) << "channel " << (int)i;
    }
}

TEST_F(MavlinkRxTest, ManualControlInvalidAxesAreNeutral)
{
    sendManual(INT16_MAX, 2000, INT16_MAX, -2000);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);

    EXPECT_EQ(readChannel(PITCH), MIDRC);
    EXPECT_EQ(readChannel(ROLL), 2000);
    EXPECT_EQ(readChannel(YAW), 1000);
    EXPECT_EQ(readChannel(THROTTLE), PWM_RANGE_MIN);
}

TEST_F(MavlinkRxTest, ManualControlFollowsRcmap)
{
    rxConfig.rcmap[ROLL] = 3;
    rxConfig.rcmap[THROTTLE] = 0;
    sendManual(0, 1000, 800, 0);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);

    EXPECT_EQ(readChannel(0), 1800);
    EXPECT_EQ(readChannel(3), 2000);
}

TEST_F(MavlinkRxTest, ManualControlAuxExtensions)
{
    sendManual(0, 0, 0, 0, (1 << 2) | (1 << 4), 1000, -1000);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);

    EXPECT_EQ(readChannel(AUX1), 2000);
    EXPECT_EQ(readChannel(AUX2), PWM_RANGE_MIN);
    EXPECT_EQ(readChannel(AUX3), 1000);
}

TEST_F(MavlinkRxTest, ManualControlNeedsLockedGcsAndOurTarget)
{
    sendManual(0, 0, 500, 0, 0, 0, 0, GCS_SYS - 1);
    EXPECT_EQ(frame(), RX_FRAME_PENDING);

    sendManual(0, 0, 500, 0, 0, 0, 0, GCS_SYS, FC_SYS + 1);
    EXPECT_EQ(frame(), RX_FRAME_PENDING);

    gcsSysid = 0;
    sendManual(0, 0, 500, 0);
    EXPECT_EQ(frame(), RX_FRAME_PENDING);
}

TEST_F(MavlinkRxTest, ManualControlFollowsMavlinkSysid)
{
    mavlinkGcsConfigMutable()->fcSysid = 7;
    sendManual(0, 0, 500, 0, 0, 0, 0, GCS_SYS, 1);
    EXPECT_EQ(frame(), RX_FRAME_PENDING);
    sendManual(0, 0, 500, 0, 0, 0, 0, GCS_SYS, 7);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
}

TEST_F(MavlinkRxTest, ManualControlIsNotQueued)
{
    sendManual(0, 0, 0, 0);
    mavlink_message_t queued;
    EXPECT_FALSE(mavlinkGetNextQueueMessage(&queued, &rxTimeMs));
}

TEST_F(MavlinkRxTest, OverrideWinsOverManualControl)
{
    uint16_t ch[18];
    for (int i = 0; i < 18; i++) {
        ch[i] = 1300;
    }
    sendManual(0, 0, 900, 0);
    sendOverride(ch);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
    EXPECT_EQ(readChannel(THROTTLE), 1300);

    sendManual(0, 0, 900, 0);
    EXPECT_EQ(frame(), RX_FRAME_PENDING);
    EXPECT_EQ(readChannel(THROTTLE), 1300);

    advanceUs(500001);
    sendManual(0, 0, 900, 0);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
    EXPECT_EQ(readChannel(THROTTLE), 1900);
}

TEST_F(MavlinkRxTest, StaleManualControlGivesNoFrames)
{
    sendManual(0, 0, 900, 0);
    advanceUs(500001);
    EXPECT_EQ(frame(), RX_FRAME_PENDING);
}

TEST_F(MavlinkRxTest, GcsNeutralFramesWhileDisarmed)
{
    gcsFresh = true;
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
    EXPECT_EQ(readChannel(ROLL), MIDRC);
    EXPECT_EQ(readChannel(PITCH), MIDRC);
    EXPECT_EQ(readChannel(YAW), MIDRC);
    EXPECT_EQ(readChannel(THROTTLE), PWM_RANGE_MIN);
    EXPECT_EQ(readChannel(AUX1), PWM_RANGE_MIN);
    EXPECT_EQ(rxRuntimeState.lastRcFrameTimeUs, fakeMicros);

    advanceUs(19999);
    EXPECT_EQ(frame(), RX_FRAME_PENDING);
    advanceUs(1);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
}

TEST_F(MavlinkRxTest, GcsNeutralNeedsFreshGcs)
{
    gcsFresh = false;
    EXPECT_EQ(frame(), RX_FRAME_PENDING);
}

TEST_F(MavlinkRxTest, GcsNeutralArmedOnlyBeforeThrottleOrInAutonomousModes)
{
    gcsFresh = true;
    armingFlags = ARMED;
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);

    throttleRaised = true;
    flightModeFlags = ANGLE_MODE;
    advanceUs(20000);
    EXPECT_EQ(frame(), RX_FRAME_PENDING);

    const uint16_t autonomousModes[] = { POS_HOLD_MODE, AUTOPILOT_MODE, GPS_RESCUE_MODE };
    for (uint16_t mode : autonomousModes) {
        flightModeFlags = mode;
        advanceUs(20000);
        EXPECT_EQ(frame(), RX_FRAME_COMPLETE) << "mode " << mode;
    }
}

TEST_F(MavlinkRxTest, GcsNeutralCarriesAStagedTakeoffIntoTheAutopilot)
{
    gcsFresh = true;
    armingFlags = ARMED;
    throttleRaised = true;
    flightModeFlags = 0;
    takingOff = true;
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);

    takingOff = false;
    advanceUs(20000);
    EXPECT_EQ(frame(), RX_FRAME_PENDING);
}

TEST_F(MavlinkRxTest, ManualControlWinsOverGcsNeutral)
{
    gcsFresh = true;
    sendManual(0, 0, 700, 0);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
    EXPECT_EQ(readChannel(THROTTLE), 1700);

    advanceUs(20000);
    EXPECT_EQ(frame(), RX_FRAME_PENDING);
}

TEST_F(MavlinkRxTest, ManualControlIgnoredWithoutRxInit)
{
    mavlinkRxConfig = NULL;
    sendManual(0, 0, 700, 0);
    mavlinkRxConfig = &rxConfig;
    EXPECT_EQ(frame(), RX_FRAME_PENDING);
}

TEST_F(MavlinkRxTest, ExpiredOverrideStaysExpiredAfterTimerWrap)
{
    uint16_t ch[18];
    for (int i = 0; i < 18; i++) {
        ch[i] = 1300;
    }
    sendOverride(ch);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
    advanceUs(500001);
    EXPECT_EQ(frame(), RX_FRAME_PENDING);

    advanceUs(UINT32_MAX - 500001 + 100);
    sendManual(0, 0, 700, 0);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
    EXPECT_EQ(readChannel(THROTTLE), 1700);
}

TEST_F(MavlinkRxTest, GcsNeutralResumesAfterLongGap)
{
    gcsFresh = true;
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
    advanceUs(0x80000000u);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
}

TEST_F(MavlinkRxTest, GcsNeutralKeepsAuxWhileArmed)
{
    gcsFresh = true;
    armingFlags = ARMED;
    throttleRaised = true;
    flightModeFlags = POS_HOLD_MODE;
    sendManual(300, 300, 700, 300, 1 << 2, 1000);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
    EXPECT_EQ(readChannel(AUX1), 2000);

    advanceUs(500001);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
    EXPECT_EQ(readChannel(ROLL), MIDRC);
    EXPECT_EQ(readChannel(PITCH), MIDRC);
    EXPECT_EQ(readChannel(YAW), MIDRC);
    EXPECT_EQ(readChannel(THROTTLE), PWM_RANGE_MIN);
    EXPECT_EQ(readChannel(AUX1), 2000);

    armingFlags = 0;
    advanceUs(20000);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
    EXPECT_EQ(readChannel(AUX1), PWM_RANGE_MIN);
}

TEST_F(MavlinkRxTest, FrameStampedAfterFrameStatusReadsTimeIsFresh)
{
    sendManual(0, 0, 700, 0);
    fakeMicros -= 10;
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
    EXPECT_EQ(readChannel(THROTTLE), 1700);
}

TEST_F(MavlinkRxTest, ManualMaskedByOverrideExpiresAcrossTimerWrap)
{
    uint16_t ch[18];
    for (int i = 0; i < 18; i++) {
        ch[i] = 1300;
    }
    sendManual(0, 0, 700, 0);
    for (int i = 0; i < 10737; i++) {
        advanceUs(400000);
        sendOverride(ch);
        frame();
    }
    advanceUs(500001);
    EXPECT_EQ(frame(), RX_FRAME_PENDING);
    EXPECT_EQ(readChannel(THROTTLE), 1300);
}

TEST_F(MavlinkRxTest, FrameWithExpiredFramesTimestampIsFresh)
{
    sendManual(0, 0, 700, 0);
    advanceUs(500001);
    EXPECT_EQ(frame(), RX_FRAME_PENDING);

    advanceUs(UINT32_MAX - 500000);
    sendManual(0, 0, 800, 0);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
    EXPECT_EQ(readChannel(THROTTLE), 1800);
}

TEST_F(MavlinkRxTest, GcsNeutralHoldsAfterGcsLossUntilTheGcsFailsafe)
{
    flyOnGcsInPosHold();
    gcsFresh = false;
    advanceUs(20000);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
    advanceUs(10000000);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
    EXPECT_EQ(readChannel(THROTTLE), PWM_RANGE_MIN);
    EXPECT_EQ(readChannel(ROLL), MIDRC);
}

TEST_F(MavlinkRxTest, GcsNeutralStopsAfterGcsLossWithTheGcsFailsafeOff)
{
    mavlinkGcsConfigMutable()->failsafeAction = MAVLINK_GCS_FS_ACTION_OFF;
    flyOnGcsInPosHold();
    gcsFresh = false;
    advanceUs(20000);
    EXPECT_EQ(frame(), RX_FRAME_PENDING);
}

TEST_F(MavlinkRxTest, GcsNeutralStopsAfterGcsLossWhileDisarmed)
{
    gcsHeartbeat();
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
    advanceUs(1000000);
    gcsHeartbeat();
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
    gcsFresh = false;
    advanceUs(20000);
    EXPECT_EQ(frame(), RX_FRAME_PENDING);
}

TEST_F(MavlinkRxTest, GcsNeutralDoesNotHoldWhenATransmitterLinkDies)
{
    uint16_t ch[18];
    for (int i = 0; i < 18; i++) {
        ch[i] = 1300;
    }
    gcsHeartbeat();
    armingFlags = ARMED;
    throttleRaised = true;
    flightModeFlags = POS_HOLD_MODE;
    sendOverride(ch);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
    advanceUs(250000);
    EXPECT_EQ(frame(), RX_FRAME_PENDING);

    advanceUs(250001);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
    EXPECT_EQ(readChannel(THROTTLE), PWM_RANGE_MIN);

    gcsFresh = false;
    advanceUs(20000);
    EXPECT_EQ(frame(), RX_FRAME_PENDING);
}

TEST_F(MavlinkRxTest, GcsNeutralHoldsWhenAHeartbeatFollowsTheLastStickFrame)
{
    uint16_t ch[18];
    for (int i = 0; i < 18; i++) {
        ch[i] = 1300;
    }
    gcsHeartbeat();
    armingFlags = ARMED;
    throttleRaised = true;
    flightModeFlags = POS_HOLD_MODE;
    sendOverride(ch);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
    advanceUs(100000);
    gcsHeartbeat();
    advanceUs(300000);
    EXPECT_EQ(frame(), RX_FRAME_PENDING);

    advanceUs(100001);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
    EXPECT_EQ(readChannel(THROTTLE), PWM_RANGE_MIN);

    gcsFresh = false;
    advanceUs(20000);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
}

TEST_F(MavlinkRxTest, GcsNeutralHoldsWhenAHeartbeatComesBeforeTheLastStickFrameIsDelivered)
{
    uint16_t ch[18];
    for (int i = 0; i < 18; i++) {
        ch[i] = 1300;
    }
    gcsHeartbeat();
    armingFlags = ARMED;
    throttleRaised = true;
    flightModeFlags = POS_HOLD_MODE;
    sendOverride(ch);
    advanceUs(10000);
    gcsHeartbeat();
    advanceUs(10000);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);

    advanceUs(480001);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
    EXPECT_EQ(readChannel(THROTTLE), PWM_RANGE_MIN);

    gcsFresh = false;
    advanceUs(20000);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
}

TEST_F(MavlinkRxTest, GcsNeutralDoesNotHoldWhenTheHeartbeatsStopBeforeTheLastStickFrame)
{
    uint16_t ch[18];
    for (int i = 0; i < 18; i++) {
        ch[i] = 1300;
    }
    gcsHeartbeat();
    armingFlags = ARMED;
    throttleRaised = true;
    flightModeFlags = POS_HOLD_MODE;
    advanceUs(50000);
    sendOverride(ch);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
    advanceUs(400000);
    EXPECT_EQ(frame(), RX_FRAME_PENDING);

    advanceUs(100001);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);

    gcsFresh = false;
    advanceUs(20000);
    EXPECT_EQ(frame(), RX_FRAME_PENDING);
}

TEST_F(MavlinkRxTest, GcsNeutralHoldsStraightAfterItStarts)
{
    gcsHeartbeat();
    armingFlags = ARMED;
    throttleRaised = true;
    flightModeFlags = POS_HOLD_MODE;
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);

    gcsFresh = false;
    advanceUs(20000);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
}

TEST_F(MavlinkRxTest, GcsNeutralHoldsAfterTheJoystickStopsAndTheGcsCarriesOn)
{
    gcsHeartbeat();
    armingFlags = ARMED;
    throttleRaised = true;
    flightModeFlags = POS_HOLD_MODE;
    sendManual(0, 0, 500, 0);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);

    advanceUs(500001);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
    advanceUs(500000);
    gcsHeartbeat();
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);

    gcsFresh = false;
    advanceUs(20000);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
}

TEST_F(MavlinkRxTest, GcsNeutralDoesNotComeBackAfterAGap)
{
    flyOnGcsInPosHold();
    flightModeFlags = ANGLE_MODE;
    advanceUs(20000);
    EXPECT_EQ(frame(), RX_FRAME_PENDING);

    gcsFresh = false;
    flightModeFlags = POS_HOLD_MODE;
    advanceUs(20000);
    EXPECT_EQ(frame(), RX_FRAME_PENDING);
}

TEST_F(MavlinkRxTest, GcsNeutralKeepsGoingThroughTheGcsFailsafe)
{
    flyOnGcsInPosHold();
    gcsFresh = false;
    advanceUs(5000000);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);

    gcsLossActive = true;
    flightModeFlags = ANGLE_MODE;
    advanceUs(20000);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);

    gcsLossActive = false;
    advanceUs(20000);
    EXPECT_EQ(frame(), RX_FRAME_PENDING);
}

TEST_F(MavlinkRxTest, GcsNeutralKeepsGoingWhenTheGcsComesBackDuringItsFailsafe)
{
    flyOnGcsInPosHold();
    gcsFresh = false;
    gcsLossActive = true;
    flightModeFlags = ANGLE_MODE;
    advanceUs(20000);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);

    advanceUs(20000);
    gcsHeartbeat();
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
}

TEST_F(MavlinkRxTest, GcsNeutralStopsWhenDisarmedAfterTheGcsFailsafe)
{
    flyOnGcsInPosHold();
    gcsFresh = false;
    gcsLossActive = true;
    advanceUs(20000);
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);

    armingFlags = 0;
    advanceUs(20000);
    EXPECT_EQ(frame(), RX_FRAME_PENDING);
}

TEST_F(MavlinkRxTest, OverrideReceivedWhileChannelsAreReadIsNotMixedOrLost)
{
    sendOverrideAll(1200);
    const timeUs_t firstFrameTimeUs = fakeMicros;
    interruptDuringChannelCopy = [this]() {
        advanceUs(4000);
        sendOverrideAll(1800);
    };

    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
    expectAllChannels(1200);
    EXPECT_EQ(rxRuntimeState.lastRcFrameTimeUs, firstFrameTimeUs);

    runMaskedInterrupt();
    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
    expectAllChannels(1800);
    EXPECT_EQ(frame(), RX_FRAME_PENDING);
}

TEST_F(MavlinkRxTest, ManualControlReceivedWhileTelemetryWritesOneIsNotMixed)
{
    mavlink_message_t msg;
    mavlink_msg_manual_control_pack_chan(GCS_SYS, GCS_COMP, MAVLINK_COMM_1, &msg, FC_SYS,
        -1000, -1000, 0, -1000, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
    interruptDuringChannelCopy = [this]() { sendManual(1000, 1000, 1000, 1000); };

    mavlinkRxHandleManualControl(&msg);
    runMaskedInterrupt();

    EXPECT_EQ(frame(), RX_FRAME_COMPLETE);
    EXPECT_EQ(readChannel(ROLL), 2000);
    EXPECT_EQ(readChannel(PITCH), 2000);
    EXPECT_EQ(readChannel(YAW), 2000);
    EXPECT_EQ(readChannel(THROTTLE), 2000);
}
