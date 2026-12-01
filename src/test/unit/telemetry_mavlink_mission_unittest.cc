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

#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

extern "C" {
    #include "platform.h"

    #include "fc/runtime_config.h"
    #include "io/gps.h"
    #include "pg/autopilot.h"
    #include "pg/flight_plan.h"
    #include "flight/flight_plan_nav.h"
    #include "telemetry/mavlink_mission.h"

    uint16_t flightModeFlags = 0;
    uint8_t stateFlags = 0;
    uint8_t armingFlags = 0;
    gpsLocation_t GPS_home_llh;
    gpsSolutionData_t gpsSol;

    // Executor mock state, driven by the tests.
    static bool s_navActive = false;
    static bool s_navInjected = false;
    static flightPlanNavState_e s_navState = FP_NAV_IDLE;
    static uint8_t s_navIndex = 0;
    static uint8_t s_navMissionIndex = 0;
    static bool s_navMissionPaused = false;
    static bool s_navFlyingMission = false;
    static int s_setCurrentArg = -1;
    static int s_saveCalls = 0;
    static uint32_t s_millis = 0;
    static flightPlanWaypointReachedFn s_reachedListener = nullptr;

    bool flightPlanNavIsActive(void) { return s_navActive; }
    bool flightPlanNavIsInjectedPlanActive(void) { return s_navInjected; }
    flightPlanNavState_e flightPlanNavGetState(void) { return s_navState; }
    uint8_t flightPlanNavGetCurrentIndex(void) { return s_navIndex; }
    uint8_t flightPlanNavGetMissionIndex(void) { return s_navMissionIndex; }
    bool flightPlanNavIsMissionPaused(void) { return s_navMissionPaused; }
    bool flightPlanNavIsFlyingMission(void) { return s_navFlyingMission; }
    bool flightPlanNavSetCurrentIndex(uint8_t index) { s_setCurrentArg = index; return true; }
    void flightPlanNavSetReachedListener(flightPlanWaypointReachedFn fn) { s_reachedListener = fn; }

    // Fixed orbit period so LOITER_TURNS <-> ORBIT conversion is deterministic.
    uint16_t flightPlanNavOrbitPeriodDs(uint16_t) { return 250; }
    static int s_missionChangedCalls = 0;
    void flightPlanNavMissionChanged(void) { s_missionChangedCalls++; }
#ifdef USE_WING
    float autopilotWingLoiterRadiusM(void) { return 60.0f; }
#endif

    void saveConfigAndNotify(void) { s_saveCalls++; }
    uint32_t millis(void) { return s_millis; }

    // Capture every message the module transmits.
    static std::vector<mavlink_message_t> *s_sent = nullptr;
    void mavlinkSendMessage(mavlink_message_t *msg) { if (s_sent) { s_sent->push_back(*msg); } }
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

// GCS identity for messages fed to the module.
static const uint8_t GCS_SYS = 255;
static const uint8_t GCS_COMP = 190;

class MavlinkMissionTest : public ::testing::Test {
protected:
    std::vector<mavlink_message_t> sent;

    void SetUp() override {
        flightModeFlags = 0;
        stateFlags = 0;
        armingFlags = 0;
        memset(&GPS_home_llh, 0, sizeof(GPS_home_llh));
        GPS_home_llh.altCm = 10000;
        ENABLE_STATE(GPS_FIX_HOME);
        memset(&gpsSol, 0, sizeof(gpsSol));

        autopilotConfig_t *cfg = autopilotConfigMutable();
        memset(cfg, 0, sizeof(*cfg));
        cfg->waypointHoldRadius = 800; // 8 m

        flightPlanConfig_t *plan = flightPlanConfigMutable();
        memset(plan, 0, sizeof(*plan));

        s_navActive = false;
        s_navInjected = false;
        s_navState = FP_NAV_IDLE;
        s_navIndex = 0;
        s_navMissionIndex = 0;
        s_navMissionPaused = false;
        s_navFlyingMission = false;
        s_setCurrentArg = -1;
        s_saveCalls = 0;
        s_millis = 0;
        s_reachedListener = nullptr;

        sent.clear();
        s_sent = &sent;

        mavMissionInit();
    }

    void feed(const mavlink_message_t &msg) {
        mavlink_message_t copy = msg;
        copy.sysid = GCS_SYS;
        copy.compid = GCS_COMP;
        mavMissionHandleMessage(&copy);
    }

    const mavlink_message_t *lastOfType(uint32_t msgid) const {
        for (auto it = sent.rbegin(); it != sent.rend(); ++it) {
            if (it->msgid == msgid) {
                return &(*it);
            }
        }
        return nullptr;
    }

    int countOfType(uint32_t msgid) const {
        int n = 0;
        for (const auto &m : sent) {
            if (m.msgid == msgid) { n++; }
        }
        return n;
    }

    // Drive one upload item and return the resulting item write.
    void sendItem(uint16_t seq, uint16_t command, uint16_t total,
                  float param1 = 0.0f, int32_t lat = 0, int32_t lon = 0, float alt = 0.0f,
                  float param4 = 0.0f, float param2 = 0.0f, float param3 = 0.0f) {
        mavlink_message_t msg;
        mavlink_msg_mission_item_int_pack(GCS_SYS, GCS_COMP, &msg,
            1, 0, seq, MAV_FRAME_GLOBAL_INT, command, /*current*/ 0, /*autocontinue*/ 1,
            param1, param2, param3, param4, lat, lon, alt, MAV_MISSION_TYPE_MISSION);
        (void)total;
        feed(msg);
    }

    void sendCount(uint16_t count) {
        mavlink_message_t msg;
        mavlink_msg_mission_count_pack(GCS_SYS, GCS_COMP, &msg,
            1, 0, count, MAV_MISSION_TYPE_MISSION, 0);
        feed(msg);
    }
};

TEST_F(MavlinkMissionTest, UploadWritesWaypointsToConfig)
{
    sendCount(3);
    // COUNT is answered with REQUEST_INT(0).
    const mavlink_message_t *req = lastOfType(MAVLINK_MSG_ID_MISSION_REQUEST_INT);
    ASSERT_NE(req, nullptr);
    mavlink_mission_request_int_t r;
    mavlink_msg_mission_request_int_decode(req, &r);
    EXPECT_EQ(r.seq, 0);

    sendItem(0, MAV_CMD_NAV_TAKEOFF, 3, 0.0f, 100, 200, 12.0f);
    sendItem(1, MAV_CMD_NAV_WAYPOINT, 3, 0.0f, 300, 400, 20.0f);
    sendItem(2, MAV_CMD_NAV_LAND, 3, 0.0f, 500, 600, 0.0f);

    // Final item is acked and the config is persisted.
    const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
    ASSERT_NE(ack, nullptr);
    mavlink_mission_ack_t a;
    mavlink_msg_mission_ack_decode(ack, &a);
    EXPECT_EQ(a.type, MAV_MISSION_ACCEPTED);
    EXPECT_EQ(s_saveCalls, 1);

    const flightPlanConfig_t *plan = flightPlanConfig();
    ASSERT_EQ(plan->waypointCount, 3);
    EXPECT_EQ(plan->waypoints[0].type, WAYPOINT_TYPE_TAKEOFF);
    EXPECT_EQ(plan->waypoints[1].type, WAYPOINT_TYPE_FLYOVER);
    EXPECT_EQ(plan->waypoints[1].latitude, 300);
    EXPECT_EQ(plan->waypoints[1].longitude, 400);
    EXPECT_EQ(plan->waypoints[2].type, WAYPOINT_TYPE_LAND);
}

TEST_F(MavlinkMissionTest, ARepeatedLastItemGetsTheAckAgain)
{
    sendCount(2);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 2, 0.0f, 100, 200, 20.0f);
    sendItem(1, MAV_CMD_NAV_WAYPOINT, 2, 0.0f, 300, 400, 20.0f);
    ASSERT_EQ(countOfType(MAVLINK_MSG_ID_MISSION_ACK), 1);

    sent.clear();
    sendItem(1, MAV_CMD_NAV_WAYPOINT, 2, 0.0f, 300, 400, 20.0f);
    const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
    ASSERT_NE(ack, nullptr);
    mavlink_mission_ack_t a;
    mavlink_msg_mission_ack_decode(ack, &a);
    EXPECT_EQ(a.type, MAV_MISSION_ACCEPTED);
    EXPECT_EQ(a.mission_type, MAV_MISSION_TYPE_MISSION);
    EXPECT_EQ(s_saveCalls, 1);

    sent.clear();
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 2, 0.0f, 100, 200, 20.0f);
    EXPECT_TRUE(sent.empty());

    sendCount(0);
    sent.clear();
    sendItem(1, MAV_CMD_NAV_WAYPOINT, 2, 0.0f, 300, 400, 20.0f);
    EXPECT_TRUE(sent.empty());
}

TEST_F(MavlinkMissionTest, ARejectedCountKeepsTheAckForARepeatedLastItem)
{
    sendCount(2);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 2, 0.0f, 100, 200, 20.0f);
    sendItem(1, MAV_CMD_NAV_WAYPOINT, 2, 0.0f, 300, 400, 20.0f);

    mavlink_message_t rally;
    mavlink_msg_mission_count_pack(GCS_SYS, GCS_COMP, &rally, 1, 0, 1, MAV_MISSION_TYPE_RALLY, 0);
    feed(rally);
    sendCount(MAX_WAYPOINTS + 1);

    sent.clear();
    sendItem(1, MAV_CMD_NAV_WAYPOINT, 2, 0.0f, 300, 400, 20.0f);
    const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
    ASSERT_NE(ack, nullptr);
    mavlink_mission_ack_t a;
    mavlink_msg_mission_ack_decode(ack, &a);
    EXPECT_EQ(a.type, MAV_MISSION_ACCEPTED);
}

TEST_F(MavlinkMissionTest, UploadRejectsUnsupportedReturnToLaunch)
{
    sendCount(2);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 2, 0.0f, 300, 400, 20.0f);
    sendItem(1, MAV_CMD_NAV_RETURN_TO_LAUNCH, 2);

    const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
    ASSERT_NE(ack, nullptr);
    mavlink_mission_ack_t result;
    mavlink_msg_mission_ack_decode(ack, &result);
    EXPECT_EQ(result.type, MAV_MISSION_UNSUPPORTED);
    EXPECT_EQ(flightPlanConfig()->waypointCount, 0);
    EXPECT_EQ(s_saveCalls, 0);
}

TEST_F(MavlinkMissionTest, RejectedUploadKeepsPreviousMission)
{
    sendCount(2);
    sendItem(0, MAV_CMD_NAV_TAKEOFF, 2, 0.0f, 100, 200, 12.0f);
    sendItem(1, MAV_CMD_NAV_WAYPOINT, 2, 0.0f, 300, 400, 20.0f);
    ASSERT_EQ(flightPlanConfig()->waypointCount, 2);
    ASSERT_EQ(s_saveCalls, 1);

    sendCount(2);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 2, 0.0f, 700, 800, 30.0f);
    sendItem(1, MAV_CMD_NAV_RETURN_TO_LAUNCH, 2);

    const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
    ASSERT_NE(ack, nullptr);
    mavlink_mission_ack_t result;
    mavlink_msg_mission_ack_decode(ack, &result);
    EXPECT_EQ(result.type, MAV_MISSION_UNSUPPORTED);
    EXPECT_EQ(s_saveCalls, 1);

    const flightPlanConfig_t *plan = flightPlanConfig();
    ASSERT_EQ(plan->waypointCount, 2);
    EXPECT_EQ(plan->waypoints[0].type, WAYPOINT_TYPE_TAKEOFF);
    EXPECT_EQ(plan->waypoints[0].latitude, 100);
    EXPECT_EQ(plan->waypoints[1].type, WAYPOINT_TYPE_FLYOVER);
    EXPECT_EQ(plan->waypoints[1].latitude, 300);
    EXPECT_EQ(plan->waypoints[1].longitude, 400);
}

TEST_F(MavlinkMissionTest, UploadCompletedWhileTheMissionIsFlownKeepsPreviousMission)
{
    sendCount(1);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 1, 0.0f, 300, 400, 20.0f);
    ASSERT_EQ(flightPlanConfig()->waypointCount, 1);
    ASSERT_EQ(s_saveCalls, 1);

    sendCount(1);
    s_navFlyingMission = true;   // pilot engages the mission during the upload
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 1, 0.0f, 700, 800, 30.0f);

    const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
    ASSERT_NE(ack, nullptr);
    mavlink_mission_ack_t result;
    mavlink_msg_mission_ack_decode(ack, &result);
    EXPECT_EQ(result.type, MAV_MISSION_DENIED);
    EXPECT_EQ(s_saveCalls, 1);
    ASSERT_EQ(flightPlanConfig()->waypointCount, 1);
    EXPECT_EQ(flightPlanConfig()->waypoints[0].latitude, 300);
    EXPECT_EQ(flightPlanConfig()->waypoints[0].longitude, 400);
}

TEST_F(MavlinkMissionTest, UploadAndClearRestartTheMission)
{
    const int before = s_missionChangedCalls;
    sendCount(1);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 1, 0.0f, 300, 400, 20.0f);
    EXPECT_EQ(s_missionChangedCalls, before + 1);

    sendCount(0);
    EXPECT_EQ(s_missionChangedCalls, before + 2);
}

TEST_F(MavlinkMissionTest, UploadWaypointAcceptsNanYaw)
{
    sendCount(1);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 1, 0.0f, 300, 400, 20.0f,
        std::numeric_limits<float>::quiet_NaN());

    const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
    ASSERT_NE(ack, nullptr);
    mavlink_mission_ack_t result;
    mavlink_msg_mission_ack_decode(ack, &result);
    EXPECT_EQ(result.type, MAV_MISSION_ACCEPTED);
    ASSERT_EQ(flightPlanConfig()->waypointCount, 1);
    EXPECT_EQ(flightPlanConfig()->waypoints[0].type, WAYPOINT_TYPE_FLYOVER);
}

TEST_F(MavlinkMissionTest, UploadTakeoffAndLandAcceptNanYaw)
{
    sendCount(2);
    sendItem(0, MAV_CMD_NAV_TAKEOFF, 2, 0.0f, 100, 200, 12.0f,
        std::numeric_limits<float>::quiet_NaN());
    sendItem(1, MAV_CMD_NAV_LAND, 2, 0.0f, 500, 600, 0.0f,
        std::numeric_limits<float>::quiet_NaN());

    const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
    ASSERT_NE(ack, nullptr);
    mavlink_mission_ack_t result;
    mavlink_msg_mission_ack_decode(ack, &result);
    EXPECT_EQ(result.type, MAV_MISSION_ACCEPTED);
    EXPECT_EQ(flightPlanConfig()->waypointCount, 2);
}

TEST_F(MavlinkMissionTest, UploadLoiterTimeRejectsNanParam4)
{
    sendCount(1);
    sendItem(0, MAV_CMD_NAV_LOITER_TIME, 1, 10.0f, 300, 400, 20.0f,
        std::numeric_limits<float>::quiet_NaN());

    const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
    ASSERT_NE(ack, nullptr);
    mavlink_mission_ack_t result;
    mavlink_msg_mission_ack_decode(ack, &result);
    EXPECT_EQ(result.type, MAV_MISSION_INVALID);
    EXPECT_EQ(flightPlanConfig()->waypointCount, 0);
}

TEST_F(MavlinkMissionTest, UploadWaypointRejectsInfiniteYaw)
{
    sendCount(1);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 1, 0.0f, 300, 400, 20.0f,
        std::numeric_limits<float>::infinity());

    const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
    ASSERT_NE(ack, nullptr);
    mavlink_mission_ack_t result;
    mavlink_msg_mission_ack_decode(ack, &result);
    EXPECT_EQ(result.type, MAV_MISSION_INVALID);
    EXPECT_EQ(flightPlanConfig()->waypointCount, 0);
}

TEST_F(MavlinkMissionTest, UploadWaypointStillRejectsOtherNanParameters)
{
    sendCount(1);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 1,
        std::numeric_limits<float>::quiet_NaN(), 300, 400, 20.0f);

    const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
    ASSERT_NE(ack, nullptr);
    mavlink_mission_ack_t result;
    mavlink_msg_mission_ack_decode(ack, &result);
    EXPECT_EQ(result.type, MAV_MISSION_INVALID);
    EXPECT_EQ(flightPlanConfig()->waypointCount, 0);
}

TEST_F(MavlinkMissionTest, UploadRejectsOutOfRangeAltitude)
{
    sendCount(1);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 1, 0.0f, 300, 400, 3.0e9f);

    const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
    ASSERT_NE(ack, nullptr);
    mavlink_mission_ack_t result;
    mavlink_msg_mission_ack_decode(ack, &result);
    EXPECT_EQ(result.type, MAV_MISSION_INVALID_PARAM7);
    EXPECT_EQ(flightPlanConfig()->waypointCount, 0);
}

TEST_F(MavlinkMissionTest, UploadMapsLoiterTurnsToOrbitHold)
{
    sendCount(1);
    sendItem(0, MAV_CMD_NAV_LOITER_TURNS, 1, /*turns*/ 3.0f, 100, 200, 15.0f);

    const flightPlanConfig_t *plan = flightPlanConfig();
    ASSERT_EQ(plan->waypointCount, 1);
    EXPECT_EQ(plan->waypoints[0].type, WAYPOINT_TYPE_HOLD);
    EXPECT_EQ(plan->waypoints[0].pattern, WAYPOINT_PATTERN_ORBIT);
    // 3 turns * 250 ds/turn (mocked orbit period) = 750 ds.
    EXPECT_EQ(plan->waypoints[0].duration, 750);
}

TEST_F(MavlinkMissionTest, UploadDefaultsPatternToNone)
{
    sendCount(1);
    sendItem(0, MAV_CMD_NAV_LOITER_TIME, 1, /*seconds*/ 5.0f, 100, 200, 15.0f);

    const flightPlanConfig_t *plan = flightPlanConfig();
    ASSERT_EQ(plan->waypointCount, 1);
    EXPECT_EQ(plan->waypoints[0].type, WAYPOINT_TYPE_HOLD);
    EXPECT_EQ(plan->waypoints[0].pattern, WAYPOINT_PATTERN_NONE);
}

TEST_F(MavlinkMissionTest, WaypointHoldTimeRoundTrips)
{
    sendCount(1);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 1, /*seconds*/ 10.0f, 100, 200, 15.0f);

    const flightPlanConfig_t *plan = flightPlanConfig();
    ASSERT_EQ(plan->waypointCount, 1);
    EXPECT_EQ(plan->waypoints[0].duration, 100);

    mavlink_message_t list;
    mavlink_msg_mission_request_list_pack(GCS_SYS, GCS_COMP, &list, 1, 0, MAV_MISSION_TYPE_MISSION);
    feed(list);
    mavlink_message_t request;
    mavlink_msg_mission_request_int_pack(GCS_SYS, GCS_COMP, &request, 1, 0, 0, MAV_MISSION_TYPE_MISSION);
    feed(request);

    const mavlink_message_t *item = lastOfType(MAVLINK_MSG_ID_MISSION_ITEM_INT);
    ASSERT_NE(item, nullptr);
    mavlink_mission_item_int_t decoded;
    mavlink_msg_mission_item_int_decode(item, &decoded);
    EXPECT_EQ(decoded.command, MAV_CMD_NAV_WAYPOINT);
    EXPECT_FLOAT_EQ(decoded.param1, 10.0f);
}

TEST_F(MavlinkMissionTest, WaypointHoldTimeSurvivesRadiusParameters)
{
    sendCount(1);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 1, /*seconds*/ 10.0f, 100, 200, 15.0f,
        /*yaw*/ 0.0f, /*acceptance radius*/ 5.0f, /*pass radius*/ 8.0f);

    const flightPlanConfig_t *plan = flightPlanConfig();
    ASSERT_EQ(plan->waypointCount, 1);
    EXPECT_EQ(plan->waypoints[0].duration, 100);
}

TEST_F(MavlinkMissionTest, UploadRejectedWhileTheMissionIsFlown)
{
    s_navFlyingMission = true;
    sendCount(2);

    const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
    ASSERT_NE(ack, nullptr);
    mavlink_mission_ack_t a;
    mavlink_msg_mission_ack_decode(ack, &a);
    EXPECT_EQ(a.type, MAV_MISSION_DENIED);
    EXPECT_EQ(countOfType(MAVLINK_MSG_ID_MISSION_REQUEST_INT), 0);
}

TEST_F(MavlinkMissionTest, UploadInGuidedFlightIsSavedAfterDisarm)
{
    armingFlags = ARMED;
    flightModeFlags = AUTOPILOT_MODE;
    s_navActive = true;
    s_navInjected = true;
    const int before = s_missionChangedCalls;
    sendCount(1);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 1, 0.0f, 300, 400, 20.0f);

    const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
    ASSERT_NE(ack, nullptr);
    mavlink_mission_ack_t a;
    mavlink_msg_mission_ack_decode(ack, &a);
    EXPECT_EQ(a.type, MAV_MISSION_ACCEPTED);
    ASSERT_EQ(flightPlanConfig()->waypointCount, 1);
    EXPECT_EQ(flightPlanConfig()->waypoints[0].latitude, 300);
    EXPECT_EQ(s_missionChangedCalls, before + 1);
    EXPECT_EQ(s_saveCalls, 0);

    mavMissionSaveIfDisarmed();
    EXPECT_EQ(s_saveCalls, 0);

    armingFlags = 0;
    mavMissionSaveIfDisarmed();
    EXPECT_EQ(s_saveCalls, 1);
    mavMissionSaveIfDisarmed();
    EXPECT_EQ(s_saveCalls, 1);
}

TEST_F(MavlinkMissionTest, ClearInFlightIsSavedAfterDisarm)
{
    sendCount(1);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 1, 0.0f, 300, 400, 20.0f);
    ASSERT_EQ(s_saveCalls, 1);

    armingFlags = ARMED;
    mavlink_message_t msg;
    mavlink_msg_mission_clear_all_pack(GCS_SYS, GCS_COMP, &msg, 1, 0, MAV_MISSION_TYPE_MISSION);
    feed(msg);

    const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
    ASSERT_NE(ack, nullptr);
    mavlink_mission_ack_t a;
    mavlink_msg_mission_ack_decode(ack, &a);
    EXPECT_EQ(a.type, MAV_MISSION_ACCEPTED);
    EXPECT_EQ(flightPlanConfig()->waypointCount, 0);
    EXPECT_EQ(s_saveCalls, 1);

    mavMissionInit();
    armingFlags = 0;
    mavMissionSaveIfDisarmed();
    EXPECT_EQ(s_saveCalls, 2);
}

TEST_F(MavlinkMissionTest, ClearRejectedWhileTheMissionIsFlown)
{
    sendCount(1);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 1, 0.0f, 300, 400, 20.0f);

    s_navFlyingMission = true;
    mavlink_message_t msg;
    mavlink_msg_mission_clear_all_pack(GCS_SYS, GCS_COMP, &msg, 1, 0, MAV_MISSION_TYPE_MISSION);
    feed(msg);

    const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
    ASSERT_NE(ack, nullptr);
    mavlink_mission_ack_t a;
    mavlink_msg_mission_ack_decode(ack, &a);
    EXPECT_EQ(a.type, MAV_MISSION_DENIED);
    EXPECT_EQ(flightPlanConfig()->waypointCount, 1);
}

static waypoint_t makeWaypoint(int32_t lat, int32_t lon, int32_t altCm, uint8_t type,
                               uint8_t pattern = WAYPOINT_PATTERN_NONE, uint16_t durationDs = 0)
{
    waypoint_t wp = {};
    wp.latitude = lat;
    wp.longitude = lon;
    wp.altitude = altCm;
    wp.duration = durationDs;
    wp.type = type;
    wp.pattern = pattern;
    return wp;
}

TEST_F(MavlinkMissionTest, DownloadEncodesWaypointsRoundTrip)
{
    flightPlanConfig_t *plan = flightPlanConfigMutable();
    plan->waypointCount = 3;
    plan->waypoints[0] = makeWaypoint(100, 200, 1200, WAYPOINT_TYPE_TAKEOFF);
    plan->waypoints[1] = makeWaypoint(300, 400, 2000, WAYPOINT_TYPE_HOLD, WAYPOINT_PATTERN_ORBIT, 300 /* 30 s */);
    plan->waypoints[2] = makeWaypoint(500, 600, 0, WAYPOINT_TYPE_LAND);

    // REQUEST_LIST -> COUNT.
    mavlink_message_t list;
    mavlink_msg_mission_request_list_pack(GCS_SYS, GCS_COMP, &list, 1, 0, MAV_MISSION_TYPE_MISSION);
    feed(list);
    const mavlink_message_t *cnt = lastOfType(MAVLINK_MSG_ID_MISSION_COUNT);
    ASSERT_NE(cnt, nullptr);
    mavlink_mission_count_t mc;
    mavlink_msg_mission_count_decode(cnt, &mc);
    EXPECT_EQ(mc.count, 3);

    auto requestItem = [&](uint16_t seq) -> uint16_t {
        mavlink_message_t req;
        mavlink_msg_mission_request_int_pack(GCS_SYS, GCS_COMP, &req, 1, 0, seq, MAV_MISSION_TYPE_MISSION);
        feed(req);
        const mavlink_message_t *item = lastOfType(MAVLINK_MSG_ID_MISSION_ITEM_INT);
        EXPECT_NE(item, nullptr);
        mavlink_mission_item_int_t it;
        mavlink_msg_mission_item_int_decode(item, &it);
        EXPECT_EQ(it.seq, seq);
        return it.command;
    };

    EXPECT_EQ(requestItem(0), MAV_CMD_NAV_TAKEOFF);
    EXPECT_EQ(requestItem(1), MAV_CMD_NAV_LOITER_TURNS); // ORBIT hold -> LOITER_TURNS
    EXPECT_EQ(requestItem(2), MAV_CMD_NAV_LAND);
}

TEST_F(MavlinkMissionTest, DownloadGivesTheRadiusTheOrbitIsFlownAt)
{
    flightPlanConfig_t *plan = flightPlanConfigMutable();
    plan->waypointCount = 1;
    plan->waypoints[0] = makeWaypoint(300, 400, 2000, WAYPOINT_TYPE_HOLD, WAYPOINT_PATTERN_ORBIT, 500);

    mavlink_message_t list;
    mavlink_msg_mission_request_list_pack(GCS_SYS, GCS_COMP, &list, 1, 0, MAV_MISSION_TYPE_MISSION);
    feed(list);
    mavlink_message_t req;
    mavlink_msg_mission_request_int_pack(GCS_SYS, GCS_COMP, &req, 1, 0, 0, MAV_MISSION_TYPE_MISSION);
    feed(req);
    const mavlink_message_t *item = lastOfType(MAVLINK_MSG_ID_MISSION_ITEM_INT);
    ASSERT_NE(item, nullptr);
    mavlink_mission_item_int_t it;
    mavlink_msg_mission_item_int_decode(item, &it);
    EXPECT_EQ(it.command, MAV_CMD_NAV_LOITER_TURNS);
    EXPECT_FLOAT_EQ(2.0f, it.param1);       // 500 ds at 250 ds a turn
#ifdef USE_WING
    EXPECT_FLOAT_EQ(60.0f, it.param3);      // a wing loiters, at the loiter radius
#else
    EXPECT_FLOAT_EQ(8.0f, it.param3);
#endif
}

TEST_F(MavlinkMissionTest, MissionItemReachedEmitted)
{
    ASSERT_NE(s_reachedListener, nullptr);
    s_reachedListener(2);

    mavMissionUpdate(0);
    const mavlink_message_t *reached = lastOfType(MAVLINK_MSG_ID_MISSION_ITEM_REACHED);
    ASSERT_NE(reached, nullptr);
    mavlink_mission_item_reached_t mr;
    mavlink_msg_mission_item_reached_decode(reached, &mr);
    EXPECT_EQ(mr.seq, 2);

    // Latched index is one-shot: a second update does not re-emit.
    sent.clear();
    mavMissionUpdate(0);
    EXPECT_EQ(countOfType(MAVLINK_MSG_ID_MISSION_ITEM_REACHED), 0);
}

TEST_F(MavlinkMissionTest, MissionCurrentReflectsExecutorState)
{
    flightPlanConfigMutable()->waypointCount = 3;
    s_navActive = true;
    s_navState = FP_NAV_TARGETING;
    s_navIndex = 1;

    mavMissionSendCurrent();
    const mavlink_message_t *cur = lastOfType(MAVLINK_MSG_ID_MISSION_CURRENT);
    ASSERT_NE(cur, nullptr);
    mavlink_mission_current_t mc;
    mavlink_msg_mission_current_decode(cur, &mc);
    EXPECT_EQ(mc.seq, 1);
    EXPECT_EQ(mc.total, 3);
    EXPECT_EQ(mc.mission_state, MISSION_STATE_ACTIVE);
}

TEST_F(MavlinkMissionTest, MissionCurrentShowsWhereAnInjectedPlanResumesTheMission)
{
    flightPlanConfigMutable()->waypointCount = 3;
    s_navActive = true;
    s_navInjected = true;
    s_navIndex = 0;
    s_navMissionIndex = 2;
    s_navMissionPaused = true;

    mavMissionSendCurrent();
    const mavlink_message_t *cur = lastOfType(MAVLINK_MSG_ID_MISSION_CURRENT);
    ASSERT_NE(cur, nullptr);
    mavlink_mission_current_t mc;
    mavlink_msg_mission_current_decode(cur, &mc);
    EXPECT_EQ(mc.seq, 2);
    EXPECT_EQ(mc.mission_state, MISSION_STATE_PAUSED);
    EXPECT_EQ(mc.mission_mode, 2);
}

TEST_F(MavlinkMissionTest, MissionCurrentWhileTheModeIsOff)
{
    flightPlanConfigMutable()->waypointCount = 3;

    mavMissionSendCurrent();
    mavlink_mission_current_t mc;
    mavlink_msg_mission_current_decode(lastOfType(MAVLINK_MSG_ID_MISSION_CURRENT), &mc);
    EXPECT_EQ(mc.seq, 0);
    EXPECT_EQ(mc.mission_state, MISSION_STATE_NOT_STARTED);

    s_navMissionIndex = 1;
    sent.clear();
    mavMissionSendCurrent();
    mavlink_msg_mission_current_decode(lastOfType(MAVLINK_MSG_ID_MISSION_CURRENT), &mc);
    EXPECT_EQ(mc.seq, 1);
    EXPECT_EQ(mc.mission_state, MISSION_STATE_NOT_STARTED);

    s_navMissionIndex = 0;
    s_navMissionPaused = true;
    sent.clear();
    mavMissionSendCurrent();
    mavlink_msg_mission_current_decode(lastOfType(MAVLINK_MSG_ID_MISSION_CURRENT), &mc);
    EXPECT_EQ(mc.seq, 0);
    EXPECT_EQ(mc.mission_state, MISSION_STATE_PAUSED);
}

TEST_F(MavlinkMissionTest, SetCurrentDispatchesAndEchoesCursor)
{
    flightPlanConfigMutable()->waypointCount = 3;
    s_navActive = true;
    s_navIndex = 2;

    mavlink_message_t sc;
    mavlink_msg_mission_set_current_pack(GCS_SYS, GCS_COMP, &sc, 1, 0, 2);
    feed(sc);

    EXPECT_EQ(s_setCurrentArg, 2);
    EXPECT_NE(lastOfType(MAVLINK_MSG_ID_MISSION_CURRENT), nullptr);
}

static uint32_t currentMissionId(std::vector<mavlink_message_t> &sent)
{
    sent.clear();
    mavMissionSendCurrent();
    EXPECT_EQ(sent.size(), 1u);
    mavlink_mission_current_t mc;
    mavlink_msg_mission_current_decode(&sent.back(), &mc);
    return mc.mission_id;
}

TEST_F(MavlinkMissionTest, MissionIdIsZeroWithoutAMission)
{
    EXPECT_EQ(currentMissionId(sent), 0u);

    mavlink_message_t list;
    mavlink_msg_mission_request_list_pack(GCS_SYS, GCS_COMP, &list, 1, 0, MAV_MISSION_TYPE_MISSION);
    feed(list);
    mavlink_mission_count_t mc;
    mavlink_msg_mission_count_decode(lastOfType(MAVLINK_MSG_ID_MISSION_COUNT), &mc);
    EXPECT_EQ(mc.count, 0);
    EXPECT_EQ(mc.opaque_id, 0u);
}

TEST_F(MavlinkMissionTest, MissionIdIsReportedOnUploadDownloadAndCurrent)
{
    sendCount(2);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 2, 0.0f, 100, 200, 20.0f);
    sendItem(1, MAV_CMD_NAV_LAND, 2, 0.0f, 300, 400, 0.0f);

    mavlink_mission_ack_t ack;
    mavlink_msg_mission_ack_decode(lastOfType(MAVLINK_MSG_ID_MISSION_ACK), &ack);
    ASSERT_EQ(ack.type, MAV_MISSION_ACCEPTED);
    const uint32_t id = ack.opaque_id;
    EXPECT_NE(id, 0u);

    // The same id streams in MISSION_CURRENT, and stays put while the plan does
    EXPECT_EQ(currentMissionId(sent), id);
    EXPECT_EQ(currentMissionId(sent), id);

    // and comes with the count of a download
    mavlink_message_t list;
    mavlink_msg_mission_request_list_pack(GCS_SYS, GCS_COMP, &list, 1, 0, MAV_MISSION_TYPE_MISSION);
    feed(list);
    mavlink_mission_count_t mc;
    mavlink_msg_mission_count_decode(lastOfType(MAVLINK_MSG_ID_MISSION_COUNT), &mc);
    EXPECT_EQ(mc.opaque_id, id);

    // A GCS that missed the ACK and repeats the last item gets the id again
    mavlink_message_t ackFromGcs;
    mavlink_msg_mission_ack_pack(GCS_SYS, GCS_COMP, &ackFromGcs, 1, 0, MAV_MISSION_ACCEPTED, MAV_MISSION_TYPE_MISSION, 0);
    feed(ackFromGcs);
    sendCount(2);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 2, 0.0f, 100, 200, 20.0f);
    sendItem(1, MAV_CMD_NAV_LAND, 2, 0.0f, 300, 400, 0.0f);
    sent.clear();
    sendItem(1, MAV_CMD_NAV_LAND, 2, 0.0f, 300, 400, 0.0f);
    mavlink_msg_mission_ack_decode(lastOfType(MAVLINK_MSG_ID_MISSION_ACK), &ack);
    EXPECT_EQ(ack.opaque_id, id);

    // Clearing the mission leaves no id
    mavlink_message_t clear;
    mavlink_msg_mission_clear_all_pack(GCS_SYS, GCS_COMP, &clear, 1, 0, MAV_MISSION_TYPE_MISSION);
    feed(clear);
    EXPECT_EQ(currentMissionId(sent), 0u);
}

// The CLI writes the stored mission directly, without the mission protocol: the id must follow.
TEST_F(MavlinkMissionTest, MissionIdFollowsADirectChangeToTheStoredPlan)
{
    flightPlanConfig_t *plan = flightPlanConfigMutable();
    plan->waypointCount = 2;
    plan->waypoints[0] = makeWaypoint(100, 200, 1200, WAYPOINT_TYPE_FLYOVER);
    plan->waypoints[1] = makeWaypoint(300, 400, 0, WAYPOINT_TYPE_LAND);
    const uint32_t id = currentMissionId(sent);
    EXPECT_NE(id, 0u);

    plan->waypoints[0].altitude = 1300;
    const uint32_t movedId = currentMissionId(sent);
    EXPECT_NE(movedId, id);

    plan->waypoints[0].altitude = 1200;
    EXPECT_EQ(currentMissionId(sent), id);

    plan->waypoints[1].speed = 300;
    EXPECT_NE(currentMissionId(sent), id);
    plan->waypoints[1].speed = 0;

    plan->waypoints[0].type = WAYPOINT_TYPE_FLYBY;
    EXPECT_NE(currentMissionId(sent), id);
    plan->waypoints[0].type = WAYPOINT_TYPE_FLYOVER;

    // Waypoints past the count are not part of the plan
    plan->waypoints[2] = makeWaypoint(1, 2, 3, WAYPOINT_TYPE_HOLD);
    EXPECT_EQ(currentMissionId(sent), id);

    plan->waypointCount = 3;
    EXPECT_NE(currentMissionId(sent), id);
}

// MAV_CMD_NAV_WAYPOINT param3, the pass radius: 0 passes through the waypoint, anything else passes by it.
TEST_F(MavlinkMissionTest, UploadMapsThePassRadiusToFlyoverOrFlyby)
{
    sendCount(5);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 5, 0.0f, 100, 200, 20.0f, 0.0f, 0.0f, 0.0f);
    sendItem(1, MAV_CMD_NAV_WAYPOINT, 5, 0.0f, 100, 200, 20.0f, 0.0f, 0.0f, 5.0f);
    sendItem(2, MAV_CMD_NAV_WAYPOINT, 5, 0.0f, 100, 200, 20.0f, 0.0f, 0.0f, -5.0f);   // counter-clockwise
    sendItem(3, MAV_CMD_NAV_SPLINE_WAYPOINT, 5, 0.0f, 100, 200, 20.0f, 0.0f, 0.0f, 0.0f);
    sendItem(4, MAV_CMD_NAV_WAYPOINT, 5, 0.0f, 100, 200, 20.0f, NAN, 0.0f, 0.0f);

    const flightPlanConfig_t *plan = flightPlanConfig();
    ASSERT_EQ(plan->waypointCount, 5);
    EXPECT_EQ(plan->waypoints[0].type, WAYPOINT_TYPE_FLYOVER);
    EXPECT_EQ(plan->waypoints[1].type, WAYPOINT_TYPE_FLYBY);
    EXPECT_EQ(plan->waypoints[2].type, WAYPOINT_TYPE_FLYBY);
    EXPECT_EQ(plan->waypoints[3].type, WAYPOINT_TYPE_FLYBY);
    EXPECT_EQ(plan->waypoints[4].type, WAYPOINT_TYPE_FLYOVER);
}

TEST_F(MavlinkMissionTest, DownloadGivesAFlybyAPassRadius)
{
    autopilotConfigMutable()->waypointArrivalRadius = 350;
    flightPlanConfig_t *plan = flightPlanConfigMutable();
    plan->waypointCount = 2;
    plan->waypoints[0] = makeWaypoint(100, 200, 1200, WAYPOINT_TYPE_FLYOVER);
    plan->waypoints[1] = makeWaypoint(300, 400, 1200, WAYPOINT_TYPE_FLYBY);

    mavlink_message_t list;
    mavlink_msg_mission_request_list_pack(GCS_SYS, GCS_COMP, &list, 1, 0, MAV_MISSION_TYPE_MISSION);
    feed(list);
    auto requestItem = [&](uint16_t seq) {
        mavlink_message_t req;
        mavlink_msg_mission_request_int_pack(GCS_SYS, GCS_COMP, &req, 1, 0, seq, MAV_MISSION_TYPE_MISSION);
        feed(req);
        mavlink_mission_item_int_t it;
        mavlink_msg_mission_item_int_decode(lastOfType(MAVLINK_MSG_ID_MISSION_ITEM_INT), &it);
        return it;
    };

    mavlink_mission_item_int_t it = requestItem(0);
    EXPECT_EQ(it.command, MAV_CMD_NAV_WAYPOINT);
    EXPECT_FLOAT_EQ(it.param3, 0.0f);
    it = requestItem(1);
    EXPECT_EQ(it.command, MAV_CMD_NAV_WAYPOINT);
    EXPECT_FLOAT_EQ(it.param3, 3.5f);

    // Without an arrival radius a fly-by still needs a pass radius above 0
    autopilotConfigMutable()->waypointArrivalRadius = 0;
    feed(list);
    requestItem(0);
    it = requestItem(1);
    EXPECT_FLOAT_EQ(it.param3, 1.0f);
}
