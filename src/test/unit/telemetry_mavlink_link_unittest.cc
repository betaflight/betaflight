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

// Compiles the telemetry_mavlink_unittest.cc tests with the mission protocol, and adds the link-up ones.
#include "telemetry_mavlink_unittest.cc"

extern "C" {
    static int missionInits;
    void mavMissionInit(void) { missionInits++; }
    bool mavMissionHandleMessage(const mavlink_message_t *) { return false; }
    void mavMissionUpdate(timeMs_t) {}
    static int missionCurrentSends;
    void mavMissionSendCurrent(void) { missionCurrentSends++; }
    static int missionSaves;
    static bool missionSavedBetweenAckAndReset;
    void mavMissionSaveIfDisarmed(void)
    {
        missionSaves++;
        if (waitForTxCalls == 1 && systemResetCalls == 0) {
            missionSavedBetweenAckAndReset = true;
        }
    }
    static std::deque<std::pair<mavlink_message_t, timeMs_t>> rxQueue;
    static bool armWhenQueueDrains;
    bool mavlinkGetNextQueueMessage(mavlink_message_t *msg, timeMs_t *rxTimeMs)
    {
        if (rxQueue.empty()) {
            if (armWhenQueueDrains) {
                ENABLE_ARMING_FLAG(ARMED);
            }
            return false;
        }
        *msg = rxQueue.front().first;
        *rxTimeMs = rxQueue.front().second;
        rxQueue.pop_front();
        return true;
    }
    void mavlinkRxHandleManualControl(const mavlink_message_t *) {}
}

class MavlinkLinkUpTest : public MavlinkTelemetryTest {
protected:
    void TearDown() override
    {
        rxPortShared = false;
        telemetrySharedPort = nullptr;
        rxQueue.clear();
        armWhenQueueDrains = false;
    }

    void queueOnReceiverPort(uint16_t command, float p1)
    {
        mavlink_message_t msg;
        mavlink_msg_command_long_pack_chan(GCS_SYS, GCS_COMP, MAVLINK_COMM_1, &msg, FC_SYS, FC_COMP, command, 0, p1, 0, 0, 0, 0, 0, 0);
        rxQueue.push_back({ msg, millis() });
    }

    void queueGcsHeartbeatOnReceiverPort()
    {
        mavlink_message_t msg;
        gcsHeartbeat(&msg, GCS_SYS, GCS_COMP, MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID);
        rxQueue.push_back({ msg, millis() });
    }

    void linkUp()
    {
        freeMAVLinkTelemetryPort();
        initMAVLinkTelemetry();
        missionInits = 0;
        checkMAVLinkTelemetryState();
    }
};

TEST_F(MavlinkLinkUpTest, OwnPortStartsTheMissionProtocol)
{
    linkUp();
    EXPECT_EQ(missionInits, 1);
}

TEST_F(MavlinkLinkUpTest, SharedReceiverPortStartsTheMissionProtocol)
{
    rxPortShared = true;
    telemetrySharedPort = &testPort;
    linkUp();
    EXPECT_EQ(missionInits, 1);
}

TEST_F(MavlinkLinkUpTest, TheReceiverRadioGatesTelemetryOnItsOwnPort)
{
    rxPortShared = true;
    telemetrySharedPort = &testPort;
    linkUp();
    tx.clear();
    mavlinkRxPortRadioStatus(0);
    tick(1100);
    EXPECT_EQ(countOf(MAVLINK_MSG_ID_HEARTBEAT), 0);

    mavlinkRxPortRadioStatus(80);
    tick(1);
    EXPECT_EQ(countOf(MAVLINK_MSG_ID_HEARTBEAT), 1);
}

TEST_F(MavlinkLinkUpTest, TheReceiverRadioDoesNotGateTelemetryOnAnotherPort)
{
    linkUp();
    tx.clear();
    mavlinkRxPortRadioStatus(0);
    tick(1100);
    EXPECT_EQ(countOf(MAVLINK_MSG_ID_HEARTBEAT), 1);
}

TEST_F(MavlinkLinkUpTest, MissionCurrentIsAOneHertzStreamBehindTheRadioGate)
{
    linkUp();
    missionCurrentSends = 0;
    tick(1100);
    EXPECT_EQ(missionCurrentSends, 1);
    tick(500);
    EXPECT_EQ(missionCurrentSends, 1);

    mavlink_message_t msg;
    radioStatus(&msg, 20);
    feed(&msg);
    tick(1100);
    EXPECT_EQ(missionCurrentSends, 1);
}

TEST_F(MavlinkLinkUpTest, PendingMissionIsSavedWithTheLinkDown)
{
    freeMAVLinkTelemetryPort();
    missionSaves = 0;
    handleMAVLinkTelemetry();
    EXPECT_EQ(missionSaves, 1);
}

TEST_F(MavlinkLinkUpTest, PendingMissionIsSavedBeforeReboot)
{
    missionSavedBetweenAckAndReset = false;
    EXPECT_EQ(ackResultFor(MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 1), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(systemResetCalls, 1);
    EXPECT_TRUE(missionSavedBetweenAckAndReset);
}

TEST_F(MavlinkLinkUpTest, TheReceiverQueueIsAnsweredWhenTelemetrySharesThePort)
{
    rxPortShared = true;
    telemetrySharedPort = &testPort;
    linkUp();
    sent.clear();
    queueOnReceiverPort(MAV_CMD_REQUEST_MESSAGE, MAVLINK_MSG_ID_AUTOPILOT_VERSION);
    tick(1);
    EXPECT_EQ(countOf(MAVLINK_MSG_ID_COMMAND_ACK), 1);
    EXPECT_EQ(countOf(MAVLINK_MSG_ID_AUTOPILOT_VERSION), 1);
}

TEST_F(MavlinkLinkUpTest, TheReceiverQueueIsDiscardedWhenTelemetryHasItsOwnPort)
{
    linkUp();
    sent.clear();
    queueOnReceiverPort(MAV_CMD_REQUEST_MESSAGE, MAVLINK_MSG_ID_AUTOPILOT_VERSION);
    tick(1);
    EXPECT_EQ(countOf(MAVLINK_MSG_ID_COMMAND_ACK), 0);
    EXPECT_EQ(countOf(MAVLINK_MSG_ID_AUTOPILOT_VERSION), 0);
    EXPECT_TRUE(rxQueue.empty());
}

TEST_F(MavlinkLinkUpTest, AQueuedGcsHeartbeatCountsFromWhenItArrived)
{
    rxPortShared = true;
    telemetrySharedPort = &testPort;
    linkUp();
    queueGcsHeartbeatOnReceiverPort();
    const timeMs_t arrivedMs = millis();
    tick(200);
    EXPECT_EQ(mavlinkGcsLastSeenMs(), arrivedMs);
}

TEST_F(MavlinkLinkUpTest, RebootOnTheReceiverPortHappensAfterAck)
{
    rxPortShared = true;
    telemetrySharedPort = &testPort;
    linkUp();
    sent.clear();
    queueOnReceiverPort(MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 1);
    tick(1);
    EXPECT_EQ(lastAck().result, MAV_RESULT_ACCEPTED);
    EXPECT_EQ(acksIn(txAtWait, MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN), 1);
    EXPECT_EQ(motorShutdownCalls, 1);
    EXPECT_EQ(systemResetCalls, 1);
}

TEST_F(MavlinkLinkUpTest, ARebootWhoseAckIsDroppedWaitsForTheRetry)
{
    rxPortShared = true;
    telemetrySharedPort = &testPort;
    linkUp();
    sent.clear();
    txFree = 0;
    queueOnReceiverPort(MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 1);
    tick(1);
    EXPECT_EQ(countOf(MAVLINK_MSG_ID_COMMAND_ACK), 0);
    EXPECT_EQ(systemResetCalls, 0);

    txFree = 1024;
    queueOnReceiverPort(MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 1);
    tick(1);
    EXPECT_EQ(acksIn(txAtWait, MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN), 1);
    EXPECT_EQ(systemResetCalls, 1);
}

TEST_F(MavlinkLinkUpTest, AnAcknowledgedRebootSurvivesALaterDroppedAck)
{
    rxPortShared = true;
    telemetrySharedPort = &testPort;
    linkUp();
    sent.clear();
    queueOnReceiverPort(MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 1);
    queueOnReceiverPort(MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 1);
    mavlink_message_t ack;
    mavlink_msg_command_ack_pack(FC_SYS, FC_COMP, &ack, MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, MAV_RESULT_ACCEPTED, 0, 0, GCS_SYS, GCS_COMP);
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    txFree = mavlink_msg_to_send_buffer(buf, &ack);
    tick(1);
    EXPECT_EQ(acksIn(txAtWait, MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN), 1);
    EXPECT_EQ(systemResetCalls, 1);
}

TEST_F(MavlinkLinkUpTest, AnArmQueuedBehindARebootIsRefused)
{
    rxPortShared = true;
    telemetrySharedPort = &testPort;
    linkUp();
    sent.clear();
    tryArmSucceeds = true;
    queueOnReceiverPort(MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 1);
    queueOnReceiverPort(MAV_CMD_COMPONENT_ARM_DISARM, 1);
    tick(1);
    EXPECT_EQ(lastAck().command, MAV_CMD_COMPONENT_ARM_DISARM);
    EXPECT_EQ(lastAck().result, MAV_RESULT_TEMPORARILY_REJECTED);
    EXPECT_EQ(tryArmCalls, 0);
    EXPECT_EQ(systemResetCalls, 1);
}

TEST_F(MavlinkLinkUpTest, RebootIsCancelledWhenTheCraftArmsBeforeItRuns)
{
    rxPortShared = true;
    telemetrySharedPort = &testPort;
    linkUp();
    sent.clear();
    queueOnReceiverPort(MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 1);
    armWhenQueueDrains = true;
    tick(1);
    EXPECT_EQ(lastAck().result, MAV_RESULT_ACCEPTED);
    EXPECT_EQ(motorShutdownCalls, 0);
    EXPECT_EQ(systemResetCalls, 0);
    EXPECT_GE(countOf(MAVLINK_MSG_ID_STATUSTEXT), 1);

    armWhenQueueDrains = false;
    DISABLE_ARMING_FLAG(ARMED);
    tick(1);
    EXPECT_EQ(systemResetCalls, 0);
}
