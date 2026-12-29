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

#include <cmath>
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
    #include "pg/pg_ids.h"
    #include "telemetry/mavlink_mission.h"
    #include "pg/mavlink_gcs.h"

    PG_REGISTER(mavlinkGcsConfig_t, mavlinkGcsConfig, PG_MAVLINK_GCS_CONFIG, 0);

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
    static bool s_missionStartPending = false;
    static bool s_navMissionComplete = false;
    static bool s_navMissionReturning = false;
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
    bool mavlinkMissionStartPending(void) { return s_missionStartPending; }
    bool flightPlanNavIsMissionComplete(void) { return s_navMissionComplete; }
    bool flightPlanNavIsMissionReturning(void) { return s_navMissionReturning; }
    bool flightPlanNavSetCurrentIndex(uint8_t index) { s_setCurrentArg = index; return true; }
    void flightPlanNavSetReachedListener(flightPlanWaypointReachedFn fn) { s_reachedListener = fn; }

    // Deterministic orbit period for the LOITER_TURNS <-> ORBIT conversion: 250 ds at the
    // default speed, longer at a set one so the conversion shows the speed it used.
    uint16_t flightPlanNavOrbitPeriodDs(uint16_t speedCmS) { return 250 + speedCmS / 10; }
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

        mavlinkGcsConfigMutable()->fcSysid = 1;

        s_navActive = false;
        s_navInjected = false;
        s_navState = FP_NAV_IDLE;
        s_navIndex = 0;
        s_navMissionIndex = 0;
        s_navMissionPaused = false;
        s_navFlyingMission = false;
        s_missionStartPending = false;
        s_navMissionComplete = false;
        s_navMissionReturning = false;
        s_setCurrentArg = -1;
        mavMissionSaveIfDisarmed();
        s_saveCalls = 0;
        s_millis = 0;
        s_reachedListener = nullptr;

        sent.clear();
        s_sent = &sent;

        reboot();
        sent.clear();
        s_saveCalls = 0;
    }

    // A reboot loads the stored plan, but forgets the numbering of its upload, as a clear does.
    void reboot() {
        const flightPlanConfig_t stored = *flightPlanConfig();
        mavMissionInit();
        mavlink_message_t clear;
        mavlink_msg_mission_clear_all_pack(GCS_SYS, GCS_COMP, &clear, 1, 0, MAV_MISSION_TYPE_MISSION);
        feed(clear);
        *flightPlanConfigMutable() = stored;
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
    sendCount(2 * MAX_WAYPOINTS + 1);   // more items than a mission can have, speed items included

    sent.clear();
    sendItem(1, MAV_CMD_NAV_WAYPOINT, 2, 0.0f, 300, 400, 20.0f);
    const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
    ASSERT_NE(ack, nullptr);
    mavlink_mission_ack_t a;
    mavlink_msg_mission_ack_decode(ack, &a);
    EXPECT_EQ(a.type, MAV_MISSION_ACCEPTED);
}

TEST_F(MavlinkMissionTest, UploadStoresReturnToLaunch)
{
    sendCount(2);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 2, 0.0f, 300, 400, 20.0f);
    mavlink_message_t msg;
    mavlink_msg_mission_item_int_pack(GCS_SYS, GCS_COMP, &msg,
        1, 0, 1, MAV_FRAME_MISSION, MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 1,
        0.0f, 0.0f, 0.0f, 0.0f, 123, 456, 78.0f, MAV_MISSION_TYPE_MISSION);
    feed(msg);

    const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
    ASSERT_NE(ack, nullptr);
    mavlink_mission_ack_t result;
    mavlink_msg_mission_ack_decode(ack, &result);
    EXPECT_EQ(result.type, MAV_MISSION_ACCEPTED);
    EXPECT_EQ(s_saveCalls, 1);

    const flightPlanConfig_t *plan = flightPlanConfig();
    ASSERT_EQ(plan->waypointCount, 2);
    EXPECT_EQ(plan->waypoints[1].type, WAYPOINT_TYPE_RTL);
    EXPECT_EQ(plan->waypoints[1].latitude, 0);
    EXPECT_EQ(plan->waypoints[1].longitude, 0);
    EXPECT_EQ(plan->waypoints[1].altitude, 0);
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
    sendItem(1, MAV_CMD_NAV_ROI, 2);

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

TEST_F(MavlinkMissionTest, UploadLoitersAcceptNanParam4)
{
    sendCount(3);
    sendItem(0, MAV_CMD_NAV_LOITER_TIME, 3, 10.0f, 300, 400, 20.0f,
        std::numeric_limits<float>::quiet_NaN());
    sendItem(1, MAV_CMD_NAV_LOITER_TURNS, 3, 2.0f, 300, 400, 20.0f,
        std::numeric_limits<float>::quiet_NaN());
    sendItem(2, MAV_CMD_NAV_LOITER_TO_ALT, 3, 0.0f, 300, 400, 20.0f,
        std::numeric_limits<float>::quiet_NaN());

    const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
    ASSERT_NE(ack, nullptr);
    mavlink_mission_ack_t result;
    mavlink_msg_mission_ack_decode(ack, &result);
    EXPECT_EQ(result.type, MAV_MISSION_ACCEPTED);
    ASSERT_EQ(flightPlanConfig()->waypointCount, 3);
    EXPECT_EQ(flightPlanConfig()->waypoints[0].type, WAYPOINT_TYPE_HOLD);
    EXPECT_EQ(flightPlanConfig()->waypoints[0].duration, 100);
    EXPECT_EQ(flightPlanConfig()->waypoints[1].pattern, WAYPOINT_PATTERN_ORBIT);
}

TEST_F(MavlinkMissionTest, UploadLoiterTimeRejectsInfiniteParam4)
{
    sendCount(1);
    sendItem(0, MAV_CMD_NAV_LOITER_TIME, 1, 10.0f, 300, 400, 20.0f,
        std::numeric_limits<float>::infinity());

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

// Reserved params default to NaN (INT32_MAX in x and y); a NaN in any other param must be one the
// command gives a meaning to.
TEST_F(MavlinkMissionTest, UploadAcceptsNanOnlyInParamsThatMayBeNan)
{
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const struct {
        uint16_t command;
        bool mayBeNan[4];
        bool hasPosition;
    } cases[] = {
        { MAV_CMD_NAV_WAYPOINT,                { false, false, false, true }, true },
        { MAV_CMD_NAV_SPLINE_WAYPOINT,         { false, true,  true,  true }, true },
        { MAV_CMD_NAV_LOITER_UNLIM,            { true,  true,  false, true }, true },
        { MAV_CMD_NAV_LOITER_TURNS,            { false, false, false, true }, true },
        { MAV_CMD_NAV_LOITER_TIME,             { false, false, false, true }, true },
        { MAV_CMD_NAV_LOITER_TO_ALT,           { false, false, true,  true }, true },
        { MAV_CMD_NAV_LAND,                    { false, false, true,  true }, true },
        { MAV_CMD_NAV_VTOL_LAND,               { false, true,  true,  true }, true },
        { MAV_CMD_NAV_PAYLOAD_PLACE,           { false, true,  true,  true }, true },
        { MAV_CMD_NAV_TAKEOFF,                 { false, true,  false, true }, true },
        { MAV_CMD_NAV_VTOL_TAKEOFF,            { true,  false, true,  true }, true },
        { MAV_CMD_NAV_CONTINUE_AND_CHANGE_ALT, { false, true,  true,  true }, false },
        { MAV_CMD_NAV_DELAY,                   { false, false, false, false }, false },
        { MAV_CMD_NAV_RETURN_TO_LAUNCH,        { true,  true,  true,  true }, false },
    };

    for (const auto &c : cases) {
        const int32_t lat = c.hasPosition ? 300 : INT32_MAX;
        const int32_t lon = c.hasPosition ? 400 : INT32_MAX;
        // The altitude is reserved too in the commands that have none
        const bool hasAlt = c.hasPosition || c.command == MAV_CMD_NAV_CONTINUE_AND_CHANGE_ALT;
        const float alt = hasAlt ? 20.0f : nan;

        // Pass 0 sends every allowed NaN at once, pass n only a NaN in param n
        for (int pass = 0; pass <= 4; pass++) {
            SCOPED_TRACE(testing::Message() << "command " << c.command << ", pass " << pass);
            float params[4];
            for (int i = 0; i < 4; i++) {
                params[i] = (pass == 0 ? c.mayBeNan[i] : pass == i + 1) ? nan : 0.0f;
            }
            const bool accepted = pass == 0 || c.mayBeNan[pass - 1];

            sendCount(0);
            sendCount(1);
            sendItem(0, c.command, 1, params[0], lat, lon, alt, params[3], params[1], params[2]);

            const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
            ASSERT_NE(ack, nullptr);
            mavlink_mission_ack_t result;
            mavlink_msg_mission_ack_decode(ack, &result);
            EXPECT_EQ(result.type, accepted ? MAV_MISSION_ACCEPTED : MAV_MISSION_INVALID);
            EXPECT_EQ(flightPlanConfig()->waypointCount, accepted ? 1 : 0);
        }
    }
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

TEST_F(MavlinkMissionTest, ASaveAfterDisarmTakesThePendingSave)
{
    armingFlags = ARMED;
    sendCount(1);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 1, 0.0f, 300, 400, 20.0f);
    ASSERT_EQ(s_saveCalls, 0);

    armingFlags = 0;
    mavlink_message_t msg;
    mavlink_msg_mission_clear_all_pack(GCS_SYS, GCS_COMP, &msg, 1, 0, MAV_MISSION_TYPE_MISSION);
    feed(msg);
    EXPECT_EQ(s_saveCalls, 1);

    mavMissionSaveIfDisarmed();
    EXPECT_EQ(s_saveCalls, 1);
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

// A pending mission ground start keeps a waypoint index into the stored
// mission, so the mission must not change until the start begins or ends.
TEST_F(MavlinkMissionTest, UploadRejectedWhileAMissionStartIsPending)
{
    s_missionStartPending = true;
    sendCount(2);

    const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
    ASSERT_NE(ack, nullptr);
    mavlink_mission_ack_t a;
    mavlink_msg_mission_ack_decode(ack, &a);
    EXPECT_EQ(a.type, MAV_MISSION_DENIED);
    EXPECT_EQ(countOfType(MAVLINK_MSG_ID_MISSION_REQUEST_INT), 0);
}

TEST_F(MavlinkMissionTest, UploadCompletedWhileAMissionStartIsPendingKeepsPreviousMission)
{
    sendCount(1);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 1, 0.0f, 300, 400, 20.0f);
    ASSERT_EQ(flightPlanConfig()->waypointCount, 1);

    sendCount(1);
    s_missionStartPending = true;   // a MISSION_START arms during the upload
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 1, 0.0f, 700, 800, 30.0f);

    const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
    ASSERT_NE(ack, nullptr);
    mavlink_mission_ack_t a;
    mavlink_msg_mission_ack_decode(ack, &a);
    EXPECT_EQ(a.type, MAV_MISSION_DENIED);
    ASSERT_EQ(flightPlanConfig()->waypointCount, 1);
    EXPECT_EQ(flightPlanConfig()->waypoints[0].latitude, 300);
}

TEST_F(MavlinkMissionTest, ClearRejectedWhileAMissionStartIsPending)
{
    sendCount(1);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 1, 0.0f, 300, 400, 20.0f);

    s_missionStartPending = true;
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

TEST_F(MavlinkMissionTest, DownloadSendsReturnToLaunchWithoutCoordinates)
{
    flightPlanConfig_t *plan = flightPlanConfigMutable();
    plan->waypointCount = 2;
    plan->waypoints[0] = makeWaypoint(100, 200, 2000, WAYPOINT_TYPE_FLYBY);
    plan->waypoints[1] = makeWaypoint(300, 400, 500, WAYPOINT_TYPE_RTL);

    mavlink_message_t list;
    mavlink_msg_mission_request_list_pack(GCS_SYS, GCS_COMP, &list, 1, 0, MAV_MISSION_TYPE_MISSION);
    feed(list);
    mavlink_message_t req;
    mavlink_msg_mission_request_int_pack(GCS_SYS, GCS_COMP, &req, 1, 0, 0, MAV_MISSION_TYPE_MISSION);
    feed(req);
    mavlink_msg_mission_request_int_pack(GCS_SYS, GCS_COMP, &req, 1, 0, 1, MAV_MISSION_TYPE_MISSION);
    feed(req);
    const mavlink_message_t *item = lastOfType(MAVLINK_MSG_ID_MISSION_ITEM_INT);
    ASSERT_NE(item, nullptr);
    mavlink_mission_item_int_t it;
    mavlink_msg_mission_item_int_decode(item, &it);
    EXPECT_EQ(it.seq, 1);
    EXPECT_EQ(it.command, MAV_CMD_NAV_RETURN_TO_LAUNCH);
    EXPECT_EQ(it.x, 0);
    EXPECT_EQ(it.y, 0);
    EXPECT_EQ(it.z, 0.0f);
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
    flightPlanConfigMutable()->waypointCount = 3;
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

TEST_F(MavlinkMissionTest, MissionCurrentStaysOnTheReturnToLaunchItemWhileItsReturnFlies)
{
    flightPlanConfigMutable()->waypointCount = 3;
    s_navActive = true;
    s_navInjected = true;
    s_navMissionReturning = true;
    s_navState = FP_NAV_TARGETING;
    s_navIndex = 0;
    s_navMissionIndex = 2;
    s_navMissionPaused = true;

    mavMissionSendCurrent();
    const mavlink_message_t *cur = lastOfType(MAVLINK_MSG_ID_MISSION_CURRENT);
    ASSERT_NE(cur, nullptr);
    mavlink_mission_current_t mc;
    mavlink_msg_mission_current_decode(cur, &mc);
    EXPECT_EQ(mc.seq, 2);
    EXPECT_EQ(mc.mission_state, MISSION_STATE_ACTIVE);
    EXPECT_EQ(mc.mission_mode, 1);
}

TEST_F(MavlinkMissionTest, MissionCurrentWhileTheModeIsOff)
{
    flightPlanConfigMutable()->waypointCount = 3;

    mavMissionSendCurrent();
    const mavlink_message_t *cur = lastOfType(MAVLINK_MSG_ID_MISSION_CURRENT);
    ASSERT_NE(cur, nullptr);
    mavlink_mission_current_t mc;
    mavlink_msg_mission_current_decode(cur, &mc);
    EXPECT_EQ(mc.seq, 0);
    EXPECT_EQ(mc.mission_state, MISSION_STATE_NOT_STARTED);

    s_navMissionIndex = 1;
    sent.clear();
    mavMissionSendCurrent();
    cur = lastOfType(MAVLINK_MSG_ID_MISSION_CURRENT);
    ASSERT_NE(cur, nullptr);
    mavlink_msg_mission_current_decode(cur, &mc);
    EXPECT_EQ(mc.seq, 1);
    EXPECT_EQ(mc.mission_state, MISSION_STATE_NOT_STARTED);

    s_navMissionIndex = 0;
    s_navMissionPaused = true;
    sent.clear();
    mavMissionSendCurrent();
    cur = lastOfType(MAVLINK_MSG_ID_MISSION_CURRENT);
    ASSERT_NE(cur, nullptr);
    mavlink_msg_mission_current_decode(cur, &mc);
    EXPECT_EQ(mc.seq, 0);
    EXPECT_EQ(mc.mission_state, MISSION_STATE_PAUSED);
}

TEST_F(MavlinkMissionTest, MissionCurrentAfterTheCompletedMissionIsReplaced)
{
    flightPlanConfigMutable()->waypointCount = 2;
    s_navActive = true;
    s_navState = FP_NAV_COMPLETE;
    s_navIndex = 2;
    s_navMissionComplete = true;

    mavMissionSendCurrent();
    const mavlink_message_t *cur = lastOfType(MAVLINK_MSG_ID_MISSION_CURRENT);
    ASSERT_NE(cur, nullptr);
    mavlink_mission_current_t mc;
    mavlink_msg_mission_current_decode(cur, &mc);
    EXPECT_EQ(mc.mission_state, MISSION_STATE_COMPLETE);

    s_navIndex = 0;
    s_navMissionComplete = false;
    sent.clear();
    mavMissionSendCurrent();
    cur = lastOfType(MAVLINK_MSG_ID_MISSION_CURRENT);
    ASSERT_NE(cur, nullptr);
    mavlink_msg_mission_current_decode(cur, &mc);
    EXPECT_EQ(mc.seq, 0);
    EXPECT_EQ(mc.total, 2);
    EXPECT_EQ(mc.mission_state, MISSION_STATE_NOT_STARTED);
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

// A download serves one plan: an edit (by CLI) part way through ends it rather than mix two plans under the
// first one's id.
TEST_F(MavlinkMissionTest, DownloadEndsWhenThePlanChangesPartWay)
{
    flightPlanConfig_t *plan = flightPlanConfigMutable();
    plan->waypointCount = 2;
    plan->waypoints[0] = makeWaypoint(100, 200, 1200, WAYPOINT_TYPE_FLYOVER);
    plan->waypoints[1] = makeWaypoint(300, 400, 0, WAYPOINT_TYPE_LAND);

    mavlink_message_t list;
    mavlink_msg_mission_request_list_pack(GCS_SYS, GCS_COMP, &list, 1, 0, MAV_MISSION_TYPE_MISSION);
    feed(list);
    mavlink_message_t req;
    mavlink_msg_mission_request_int_pack(GCS_SYS, GCS_COMP, &req, 1, 0, 0, MAV_MISSION_TYPE_MISSION);
    feed(req);
    ASSERT_NE(lastOfType(MAVLINK_MSG_ID_MISSION_ITEM_INT), nullptr);

    // Same count, different altitude: the seq still resolves, the plan does not.
    plan->waypoints[1].altitude = 500;
    sent.clear();
    mavlink_msg_mission_request_int_pack(GCS_SYS, GCS_COMP, &req, 1, 0, 1, MAV_MISSION_TYPE_MISSION);
    feed(req);
    EXPECT_EQ(lastOfType(MAVLINK_MSG_ID_MISSION_ITEM_INT), nullptr);
    const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
    ASSERT_NE(ack, nullptr);
    mavlink_mission_ack_t a;
    mavlink_msg_mission_ack_decode(ack, &a);
    EXPECT_EQ(a.type, MAV_MISSION_OPERATION_CANCELLED);
}

// The ACK for an upload names the plan that upload stored, even when repeated after the plan has since
// changed (by CLI); MISSION_CURRENT reports the change.
TEST_F(MavlinkMissionTest, ARepeatedAckKeepsTheIdOfThePlanItAccepted)
{
    sendCount(2);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 2, 0.0f, 100, 200, 20.0f);
    sendItem(1, MAV_CMD_NAV_LAND, 2, 0.0f, 300, 400, 0.0f);
    mavlink_mission_ack_t ack;
    mavlink_msg_mission_ack_decode(lastOfType(MAVLINK_MSG_ID_MISSION_ACK), &ack);
    const uint32_t id = ack.opaque_id;
    ASSERT_NE(id, 0u);

    flightPlanConfigMutable()->waypoints[0].altitude += 100;
    sent.clear();
    sendItem(1, MAV_CMD_NAV_LAND, 2, 0.0f, 300, 400, 0.0f);
    mavlink_msg_mission_ack_decode(lastOfType(MAVLINK_MSG_ID_MISSION_ACK), &ack);
    EXPECT_EQ(ack.type, MAV_MISSION_ACCEPTED);
    EXPECT_EQ(ack.opaque_id, id);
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

static waypoint_t withSpeed(waypoint_t wp, uint16_t speedCmS)
{
    wp.speed = speedCmS;
    return wp;
}

class MavlinkMissionSpeedTest : public MavlinkMissionTest {
protected:
    std::vector<mavlink_mission_item_int_t> download() {
        std::vector<mavlink_mission_item_int_t> items;
        mavlink_message_t list;
        mavlink_msg_mission_request_list_pack(GCS_SYS, GCS_COMP, &list, 1, 0, MAV_MISSION_TYPE_MISSION);
        feed(list);
        mavlink_mission_count_t mc;
        mavlink_msg_mission_count_decode(lastOfType(MAVLINK_MSG_ID_MISSION_COUNT), &mc);
        for (uint16_t seq = 0; seq < mc.count; seq++) {
            mavlink_message_t req;
            mavlink_msg_mission_request_int_pack(GCS_SYS, GCS_COMP, &req, 1, 0, seq, MAV_MISSION_TYPE_MISSION);
            sent.clear();
            feed(req);
            const mavlink_message_t *item = lastOfType(MAVLINK_MSG_ID_MISSION_ITEM_INT);
            EXPECT_NE(item, nullptr);
            if (!item) {
                break;
            }
            mavlink_mission_item_int_t it;
            mavlink_msg_mission_item_int_decode(item, &it);
            EXPECT_EQ(it.seq, seq);
            items.push_back(it);
        }
        return items;
    }

    // Upload as a GCS would send back what it downloaded; returns the final ACK.
    mavlink_mission_ack_t upload(std::vector<mavlink_mission_item_int_t> items) {
        sendCount(items.size());
        for (auto &it : items) {
            it.target_system = 1;
            it.target_component = 0;
            mavlink_message_t msg;
            mavlink_msg_mission_item_int_encode(GCS_SYS, GCS_COMP, &msg, &it);
            feed(msg);
        }
        mavlink_mission_ack_t ack = {};
        const mavlink_message_t *m = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
        EXPECT_NE(m, nullptr);
        if (m) {
            mavlink_msg_mission_ack_decode(m, &ack);
        }
        return ack;
    }

    mavlink_mission_item_int_t speedItem(float speedMps) {
        mavlink_mission_item_int_t it = {};
        it.frame = MAV_FRAME_MISSION;
        it.command = MAV_CMD_DO_CHANGE_SPEED;
        it.param1 = SPEED_TYPE_GROUNDSPEED;
        it.param2 = speedMps;
        it.param3 = -1.0f;
        it.autocontinue = 1;
        it.mission_type = MAV_MISSION_TYPE_MISSION;
        return it;
    }

    mavlink_mission_item_int_t waypointItem(int32_t lat, int32_t lon) {
        mavlink_mission_item_int_t it = {};
        it.frame = MAV_FRAME_GLOBAL_INT;
        it.command = MAV_CMD_NAV_WAYPOINT;
        it.x = lat;
        it.y = lon;
        it.z = 20.0f;
        it.autocontinue = 1;
        it.mission_type = MAV_MISSION_TYPE_MISSION;
        return it;
    }

    // 0: FLYOVER, 1: speed 5 m/s, 2: FLYOVER, 3: FLYOVER, 4: default speed, 5: FLYOVER
    void storeSpeedPlan() {
        flightPlanConfig_t *plan = flightPlanConfigMutable();
        plan->waypointCount = 4;
        plan->waypoints[0] = makeWaypoint(100, 100, 2000, WAYPOINT_TYPE_FLYOVER);
        plan->waypoints[1] = withSpeed(makeWaypoint(200, 200, 2000, WAYPOINT_TYPE_FLYOVER), 500);
        plan->waypoints[2] = withSpeed(makeWaypoint(300, 300, 2000, WAYPOINT_TYPE_FLYOVER), 500);
        plan->waypoints[3] = makeWaypoint(400, 400, 2000, WAYPOINT_TYPE_FLYOVER);
    }

    mavlink_mission_current_t current() {
        sent.clear();
        mavMissionSendCurrent();
        mavlink_mission_current_t mc;
        mavlink_msg_mission_current_decode(lastOfType(MAVLINK_MSG_ID_MISSION_CURRENT), &mc);
        return mc;
    }
};

TEST_F(MavlinkMissionSpeedTest, DownloadLeadsAChangedSpeedWithASpeedItem)
{
    storeSpeedPlan();
    const auto items = download();
    ASSERT_EQ(items.size(), 6u);
    EXPECT_EQ(items[0].command, MAV_CMD_NAV_WAYPOINT);
    EXPECT_EQ(items[1].command, MAV_CMD_DO_CHANGE_SPEED);
    EXPECT_FLOAT_EQ(items[1].param1, SPEED_TYPE_GROUNDSPEED);
    EXPECT_FLOAT_EQ(items[1].param2, 5.0f);
    EXPECT_EQ(items[2].command, MAV_CMD_NAV_WAYPOINT);
    EXPECT_EQ(items[2].x, 200);
    EXPECT_EQ(items[3].command, MAV_CMD_NAV_WAYPOINT);
    EXPECT_EQ(items[3].x, 300);
    EXPECT_EQ(items[4].command, MAV_CMD_DO_CHANGE_SPEED);
    EXPECT_FLOAT_EQ(items[4].param2, -2.0f);
    EXPECT_EQ(items[5].command, MAV_CMD_NAV_WAYPOINT);
    EXPECT_EQ(items[5].x, 400);
}

// Everything the stored mission keeps that MAVLink has vocabulary for survives a download and
// upload: speeds, flyover and fly-by, orbit turns at the leg's speed, and modifiers between legs.
TEST_F(MavlinkMissionSpeedTest, DownloadThenUploadRestoresTheMission)
{
    autopilotConfigMutable()->waypointArrivalRadius = 500;
    flightPlanConfig_t *plan = flightPlanConfigMutable();
    plan->waypointCount = 9;
    plan->waypoints[0] = makeWaypoint(100, 200, 11200, WAYPOINT_TYPE_TAKEOFF);
    plan->waypoints[1] = withSpeed(makeWaypoint(300, 400, 12000, WAYPOINT_TYPE_FLYOVER, WAYPOINT_PATTERN_NONE, 20), 333);
    plan->waypoints[2] = withSpeed(makeWaypoint(500, 600, 12000, WAYPOINT_TYPE_FLYBY), 333);
    plan->waypoints[3] = makeWaypoint(0, 0, 13000, WAYPOINT_TYPE_ALT_CHANGE, 1);
    plan->waypoints[4] = withSpeed(makeWaypoint(700, 800, 13000, WAYPOINT_TYPE_HOLD, WAYPOINT_PATTERN_ORBIT, 560), 300);
    plan->waypoints[5] = makeWaypoint(0, 0, 0, WAYPOINT_TYPE_DELAY, WAYPOINT_PATTERN_NONE, 50);
    plan->waypoints[6] = withSpeed(makeWaypoint(900, 1000, 12500, WAYPOINT_TYPE_FLYBY), 1200);
    plan->waypoints[7] = makeWaypoint(1100, 1200, 12500, WAYPOINT_TYPE_FLYOVER);
    plan->waypoints[8] = makeWaypoint(1300, 1400, 10000, WAYPOINT_TYPE_LAND);
    const flightPlanConfig_t stored = *plan;
    const uint32_t storedId = current().mission_id;

    const auto items = download();
    // 9 waypoints and 4 speed changes: to 3.33, to 3, to 12 and back to the default
    ASSERT_EQ(items.size(), 13u);
    EXPECT_FLOAT_EQ(items[1].param2, 3.33f);
    EXPECT_FLOAT_EQ(items[2].param3, 0.0f);     // FLYOVER passes through
    EXPECT_FLOAT_EQ(items[3].param3, 5.0f);     // FLYBY passes by
    EXPECT_EQ(items[6].command, MAV_CMD_NAV_LOITER_TURNS);
    EXPECT_FLOAT_EQ(items[6].param1, 2.0f);     // 560 ds at 280 ds a turn at 3 m/s
    // Positional items leave the yaw to the vehicle (NaN); 0 would be north
    EXPECT_TRUE(std::isnan(items[0].param4));
    EXPECT_TRUE(std::isnan(items[2].param4));
    EXPECT_TRUE(std::isnan(items[6].param4));
    EXPECT_EQ(items[4].command, MAV_CMD_NAV_CONTINUE_AND_CHANGE_ALT);
    EXPECT_FLOAT_EQ(items[4].param4, 0.0f);
    // A delay in seconds: hour, minute and second are -1, "ignore"
    EXPECT_EQ(items[7].command, MAV_CMD_NAV_DELAY);
    EXPECT_FLOAT_EQ(items[7].param2, -1.0f);
    EXPECT_FLOAT_EQ(items[7].param3, -1.0f);
    EXPECT_FLOAT_EQ(items[7].param4, -1.0f);

    memset(plan, 0, sizeof(*plan));
    const mavlink_mission_ack_t ack = upload(items);
    EXPECT_EQ(ack.type, MAV_MISSION_ACCEPTED);
    EXPECT_EQ(ack.opaque_id, storedId);

    ASSERT_EQ(plan->waypointCount, stored.waypointCount);
    for (unsigned i = 0; i < stored.waypointCount; i++) {
        const waypoint_t &want = stored.waypoints[i];
        const waypoint_t &got = plan->waypoints[i];
        EXPECT_EQ(got.type, want.type) << i;
        EXPECT_EQ(got.latitude, want.latitude) << i;
        EXPECT_EQ(got.longitude, want.longitude) << i;
        EXPECT_EQ(got.altitude, want.altitude) << i;
        EXPECT_EQ(got.speed, want.speed) << i;
        EXPECT_EQ(got.duration, want.duration) << i;
        EXPECT_EQ(got.pattern, want.pattern) << i;
    }
    EXPECT_EQ(current().mission_id, storedId);
}

// Turns that are not whole must not lose a decisecond, which would change the plan id.
TEST_F(MavlinkMissionSpeedTest, PartialOrbitTurnsRoundTrip)
{
    flightPlanConfig_t *plan = flightPlanConfigMutable();
    plan->waypointCount = 2;
    plan->waypoints[0] = makeWaypoint(100, 200, 12000, WAYPOINT_TYPE_HOLD, WAYPOINT_PATTERN_ORBIT, 253);
    plan->waypoints[1] = withSpeed(makeWaypoint(300, 400, 12000, WAYPOINT_TYPE_HOLD, WAYPOINT_PATTERN_ORBIT, 175), 200);
    const uint32_t storedId = current().mission_id;

    const mavlink_mission_ack_t ack = upload(download());
    EXPECT_EQ(ack.type, MAV_MISSION_ACCEPTED);
    EXPECT_EQ(plan->waypoints[0].duration, 253);
    EXPECT_EQ(plan->waypoints[1].duration, 175);
    EXPECT_EQ(ack.opaque_id, storedId);
}

// The params of an RTL item are empty, so they are 0 and not NaN: an upload refuses a NaN there.
TEST_F(MavlinkMissionSpeedTest, AReturnToLaunchRoundTripsAtTheSpeedInEffect)
{
    mavlink_mission_item_int_t rtl = {};
    rtl.frame = MAV_FRAME_MISSION;
    rtl.command = MAV_CMD_NAV_RETURN_TO_LAUNCH;
    rtl.autocontinue = 1;
    rtl.mission_type = MAV_MISSION_TYPE_MISSION;
    std::vector<mavlink_mission_item_int_t> uploaded = { speedItem(5.0f), waypointItem(100, 200), rtl };
    for (unsigned i = 0; i < uploaded.size(); i++) {
        uploaded[i].seq = i;
    }
    const mavlink_mission_ack_t first = upload(uploaded);
    ASSERT_EQ(first.type, MAV_MISSION_ACCEPTED);

    // The canonical numbering must be the same
    reboot();
    const auto items = download();
    ASSERT_EQ(items.size(), 3u);
    EXPECT_EQ(items[0].command, MAV_CMD_DO_CHANGE_SPEED);
    EXPECT_EQ(items[1].command, MAV_CMD_NAV_WAYPOINT);
    EXPECT_EQ(items[2].command, MAV_CMD_NAV_RETURN_TO_LAUNCH);
    EXPECT_FLOAT_EQ(items[2].param4, 0.0f);

    const mavlink_mission_ack_t second = upload(items);
    EXPECT_EQ(second.type, MAV_MISSION_ACCEPTED);
    EXPECT_EQ(second.opaque_id, first.opaque_id);
}

// MAV_FRAME_GLOBAL supersedes MAV_FRAME_GLOBAL_INT; items without coordinates have no such frame.
TEST_F(MavlinkMissionSpeedTest, DownloadGivesTheFrameOfEachItem)
{
    flightPlanConfig_t *plan = flightPlanConfigMutable();
    plan->waypointCount = 4;
    plan->waypoints[0] = makeWaypoint(100, 200, 12000, WAYPOINT_TYPE_FLYOVER);
    plan->waypoints[1] = makeWaypoint(0, 0, 13000, WAYPOINT_TYPE_ALT_CHANGE, 1);
    plan->waypoints[2] = makeWaypoint(0, 0, 0, WAYPOINT_TYPE_DELAY, WAYPOINT_PATTERN_NONE, 50);
    plan->waypoints[3] = makeWaypoint(0, 0, 0, WAYPOINT_TYPE_RTL);
    const auto items = download();
    ASSERT_EQ(items.size(), 4u);
    EXPECT_EQ(items[0].frame, MAV_FRAME_GLOBAL);
    EXPECT_EQ(items[1].frame, MAV_FRAME_GLOBAL);    // its altitude is above mean sea level
    EXPECT_EQ(items[2].frame, MAV_FRAME_MISSION);
    EXPECT_EQ(items[3].frame, MAV_FRAME_MISSION);
}

TEST_F(MavlinkMissionSpeedTest, UploadAppliesASpeedToTheWaypointsThatFollow)
{
    std::vector<mavlink_mission_item_int_t> items = {
        waypointItem(1, 1),
        speedItem(4.0f),
        waypointItem(2, 2),
        speedItem(-1.0f),           // no change
        waypointItem(3, 3),
        speedItem(-2.0f),           // the default
        waypointItem(4, 4),
        speedItem(2.5f),
        speedItem(6.0f),            // the last one counts
    };
    items.push_back(waypointItem(5, 5));
    for (uint16_t seq = 0; seq < items.size(); seq++) {
        items[seq].seq = seq;
    }
    EXPECT_EQ(upload(items).type, MAV_MISSION_ACCEPTED);

    const flightPlanConfig_t *plan = flightPlanConfig();
    ASSERT_EQ(plan->waypointCount, 5);
    EXPECT_EQ(plan->waypoints[0].speed, 0);
    EXPECT_EQ(plan->waypoints[1].speed, 400);
    EXPECT_EQ(plan->waypoints[2].speed, 400);
    EXPECT_EQ(plan->waypoints[3].speed, 0);
    EXPECT_EQ(plan->waypoints[4].speed, 600);
}

TEST_F(MavlinkMissionSpeedTest, UploadRejectsANonsenseSpeed)
{
    storeSpeedPlan();
    const flightPlanConfig_t stored = *flightPlanConfig();

    for (float speed : { 0.0f, std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity() }) {
        std::vector<mavlink_mission_item_int_t> items = { speedItem(speed), waypointItem(1, 1) };
        items[1].seq = 1;
        EXPECT_EQ(upload(items).type, MAV_MISSION_INVALID_PARAM2) << speed;
        EXPECT_EQ(0, memcmp(&stored, flightPlanConfig(), sizeof(stored)));
    }
}

// Negative speeds other than -1 and -2 are refused, not taken as "no change" or "default".
TEST_F(MavlinkMissionSpeedTest, UploadRejectsOtherNegativeSpeeds)
{
    storeSpeedPlan();
    const flightPlanConfig_t stored = *flightPlanConfig();

    for (float speed : { -0.5f, -1.5f, -3.0f, -100.0f }) {
        std::vector<mavlink_mission_item_int_t> items = { speedItem(speed), waypointItem(1, 1) };
        items[1].seq = 1;
        EXPECT_EQ(upload(items).type, MAV_MISSION_INVALID_PARAM2) << speed;
        EXPECT_EQ(0, memcmp(&stored, flightPlanConfig(), sizeof(stored)));
    }
}

// A throttle change is refused with INVALID_PARAM3, not accepted and ignored.
TEST_F(MavlinkMissionSpeedTest, UploadRejectsAThrottleChange)
{
    storeSpeedPlan();
    const flightPlanConfig_t stored = *flightPlanConfig();

    for (float throttle : { 50.0f, -3.0f, std::numeric_limits<float>::quiet_NaN() }) {
        std::vector<mavlink_mission_item_int_t> items = { speedItem(4.0f), waypointItem(1, 1) };
        items[0].param3 = throttle;
        items[1].seq = 1;
        EXPECT_EQ(upload(items).type, MAV_MISSION_INVALID_PARAM3) << throttle;
        EXPECT_EQ(0, memcmp(&stored, flightPlanConfig(), sizeof(stored)));
    }

    for (float throttle : { -1.0f, -2.0f, 0.0f }) {
        std::vector<mavlink_mission_item_int_t> items = { speedItem(4.0f), waypointItem(1, 1) };
        items[0].param3 = throttle;
        items[1].seq = 1;
        EXPECT_EQ(upload(items).type, MAV_MISSION_ACCEPTED) << throttle;
        EXPECT_EQ(flightPlanConfig()->waypoints[0].speed, 400) << throttle;
    }
}

// MAVLink has no command for a yaw rate limit (NAV_SET_YAW_SPEED's param2 is a
// vehicle speed): a CLI YAW_RATE stays stored but is no mission item.
TEST_F(MavlinkMissionSpeedTest, AYawRateIsNoMissionItem)
{
    flightPlanConfig_t *plan = flightPlanConfigMutable();
    plan->waypointCount = 4;
    plan->waypoints[0] = makeWaypoint(100, 100, 2000, WAYPOINT_TYPE_FLYOVER);
    plan->waypoints[1] = withSpeed(makeWaypoint(0, 0, 0, WAYPOINT_TYPE_YAW_RATE), 45);
    plan->waypoints[2] = withSpeed(makeWaypoint(300, 300, 2000, WAYPOINT_TYPE_FLYOVER), 500);
    plan->waypoints[3] = makeWaypoint(400, 400, 2000, WAYPOINT_TYPE_FLYOVER);

    const auto items = download();
    ASSERT_EQ(items.size(), 5u);
    for (const auto &it : items) {
        EXPECT_NE(it.command, MAV_CMD_NAV_SET_YAW_SPEED);
    }
    EXPECT_EQ(items[0].x, 100);
    EXPECT_EQ(items[1].command, MAV_CMD_DO_CHANGE_SPEED);
    EXPECT_EQ(items[2].x, 300);
    EXPECT_EQ(items[3].command, MAV_CMD_DO_CHANGE_SPEED);
    EXPECT_EQ(items[4].x, 400);

    // A start at the item after the yaw rate starts at the yaw rate, which modifies its leg
    uint8_t index;
    ASSERT_TRUE(mavMissionItemToWaypointIndex(2, &index));
    EXPECT_EQ(index, 1);
    ASSERT_TRUE(mavMissionItemToWaypointIndex(1, &index));     // its speed item
    EXPECT_EQ(index, 1);
    ASSERT_TRUE(mavMissionItemToWaypointIndex(0, &index));
    EXPECT_EQ(index, 0);
    ASSERT_TRUE(mavMissionItemToWaypointIndex(4, &index));
    EXPECT_EQ(index, 3);

    // At the yaw rate, the current item is the one it leads to
    s_navActive = true;
    s_navState = FP_NAV_TARGETING;
    s_navIndex = 1;
    EXPECT_EQ(current().seq, 2);
    EXPECT_EQ(current().total, 5);

    // and a download marks that item as current, as MISSION_CURRENT does
    const auto atYawRate = download();
    ASSERT_EQ(atYawRate.size(), 5u);
    for (unsigned seq = 0; seq < atYawRate.size(); seq++) {
        EXPECT_EQ(atYawRate[seq].current, seq == 2 ? 1 : 0) << seq;
    }

    s_navIndex = 3;
    EXPECT_EQ(current().seq, 4);
}

// A default MISSION_START (item 0) applies a leading yaw rate before the takeoff
TEST_F(MavlinkMissionSpeedTest, AStartAtTheFirstItemIncludesALeadingYawRate)
{
    flightPlanConfig_t *plan = flightPlanConfigMutable();
    plan->waypointCount = 3;
    plan->waypoints[0] = withSpeed(makeWaypoint(0, 0, 0, WAYPOINT_TYPE_YAW_RATE), 45);
    plan->waypoints[1] = makeWaypoint(100, 100, 2000, WAYPOINT_TYPE_TAKEOFF);
    plan->waypoints[2] = makeWaypoint(200, 200, 2000, WAYPOINT_TYPE_FLYOVER);

    uint8_t index;
    ASSERT_TRUE(mavMissionItemToWaypointIndex(0, &index));
    EXPECT_EQ(index, 0);
    ASSERT_TRUE(mavMissionItemToWaypointIndex(1, &index));
    EXPECT_EQ(index, 2);
    EXPECT_FALSE(mavMissionItemToWaypointIndex(2, &index));
}

TEST_F(MavlinkMissionSpeedTest, UploadRejectsSetYawSpeed)
{
    storeSpeedPlan();
    const flightPlanConfig_t stored = *flightPlanConfig();

    mavlink_mission_item_int_t yaw = {};
    yaw.seq = 1;
    yaw.frame = MAV_FRAME_MISSION;
    yaw.command = MAV_CMD_NAV_SET_YAW_SPEED;
    yaw.param2 = 45.0f;
    yaw.autocontinue = 1;
    yaw.mission_type = MAV_MISSION_TYPE_MISSION;
    std::vector<mavlink_mission_item_int_t> items = { waypointItem(1, 1), yaw, waypointItem(2, 2) };
    items[2].seq = 2;
    EXPECT_EQ(upload(items).type, MAV_MISSION_UNSUPPORTED);
    EXPECT_EQ(0, memcmp(&stored, flightPlanConfig(), sizeof(stored)));
}

TEST_F(MavlinkMissionSpeedTest, UploadRejectsAClimbOrDescentSpeed)
{
    storeSpeedPlan();
    const flightPlanConfig_t stored = *flightPlanConfig();

    for (float type : { (float)SPEED_TYPE_CLIMB_SPEED, (float)SPEED_TYPE_DESCENT_SPEED, 1.5f,
                        std::numeric_limits<float>::quiet_NaN() }) {
        std::vector<mavlink_mission_item_int_t> items = { speedItem(4.0f), waypointItem(1, 1) };
        items[0].param1 = type;
        items[1].seq = 1;
        EXPECT_EQ(upload(items).type, MAV_MISSION_INVALID_PARAM1) << type;
        EXPECT_EQ(0, memcmp(&stored, flightPlanConfig(), sizeof(stored)));
    }

    std::vector<mavlink_mission_item_int_t> items = { speedItem(4.0f), waypointItem(1, 1) };
    items[0].param1 = SPEED_TYPE_AIRSPEED;
    items[1].seq = 1;
    EXPECT_EQ(upload(items).type, MAV_MISSION_ACCEPTED);
    EXPECT_EQ(flightPlanConfig()->waypoints[0].speed, 400);
}

// Speed items alone store no waypoint: the upload is rejected, not taken as a
// clear that would download as no items.
TEST_F(MavlinkMissionSpeedTest, UploadOfOnlySpeedItemsKeepsThePreviousMission)
{
    storeSpeedPlan();
    const flightPlanConfig_t stored = *flightPlanConfig();

    std::vector<mavlink_mission_item_int_t> items = { speedItem(5.0f), speedItem(6.0f) };
    items[1].seq = 1;
    EXPECT_EQ(upload(items).type, MAV_MISSION_INVALID);
    EXPECT_EQ(0, memcmp(&stored, flightPlanConfig(), sizeof(stored)));
}

// The count is of items; the limit is of the waypoints they store.
TEST_F(MavlinkMissionSpeedTest, UploadLimitsTheWaypointsNotTheItems)
{
    std::vector<mavlink_mission_item_int_t> items;
    for (int i = 0; i < MAX_WAYPOINTS; i++) {
        items.push_back(speedItem(1.0f + i));
        items.push_back(waypointItem(i, i));
    }
    for (uint16_t seq = 0; seq < items.size(); seq++) {
        items[seq].seq = seq;
    }
    EXPECT_EQ(upload(items).type, MAV_MISSION_ACCEPTED);
    EXPECT_EQ(flightPlanConfig()->waypointCount, MAX_WAYPOINTS);
    EXPECT_EQ(flightPlanConfig()->waypoints[MAX_WAYPOINTS - 1].speed, 100 * MAX_WAYPOINTS);

    storeSpeedPlan();
    const flightPlanConfig_t stored = *flightPlanConfig();
    items.clear();
    for (int i = 0; i <= MAX_WAYPOINTS; i++) {
        items.push_back(waypointItem(i, i));
        items.back().seq = i;
    }
    EXPECT_EQ(upload(items).type, MAV_MISSION_NO_SPACE);
    EXPECT_EQ(0, memcmp(&stored, flightPlanConfig(), sizeof(stored)));
}

TEST_F(MavlinkMissionSpeedTest, MissionCurrentGivesTheItemOfTheWaypoint)
{
    storeSpeedPlan();
    s_navActive = true;
    s_navState = FP_NAV_TARGETING;

    s_navIndex = 0;
    EXPECT_EQ(current().seq, 0);
    EXPECT_EQ(current().total, 6);
    s_navIndex = 1;
    EXPECT_EQ(current().seq, 2);
    s_navIndex = 2;
    EXPECT_EQ(current().seq, 3);
    s_navIndex = 3;
    EXPECT_EQ(current().seq, 5);

    // The download marks the waypoint item, not its speed item, as current
    s_navIndex = 1;
    const auto items = download();
    EXPECT_EQ(items[1].current, 0);
    EXPECT_EQ(items[2].current, 1);
}

TEST_F(MavlinkMissionSpeedTest, ItemReachedGivesTheItemOfTheWaypoint)
{
    storeSpeedPlan();
    for (const auto &reached : { std::make_pair(0, 0), std::make_pair(1, 2), std::make_pair(2, 3), std::make_pair(3, 5) }) {
        sent.clear();
        s_reachedListener(reached.first);
        mavMissionUpdate(0);
        mavlink_mission_item_reached_t mr;
        mavlink_msg_mission_item_reached_decode(lastOfType(MAVLINK_MSG_ID_MISSION_ITEM_REACHED), &mr);
        EXPECT_EQ(mr.seq, reached.second) << reached.first;
    }
}

TEST_F(MavlinkMissionSpeedTest, SetCurrentGivesTheWaypointOfTheItem)
{
    storeSpeedPlan();
    // A speed item gives the waypoint it leads
    for (const auto &item : { std::make_pair(0, 0), std::make_pair(1, 1), std::make_pair(2, 1),
                              std::make_pair(3, 2), std::make_pair(4, 3), std::make_pair(5, 3) }) {
        s_setCurrentArg = -1;
        mavlink_message_t sc;
        mavlink_msg_mission_set_current_pack(GCS_SYS, GCS_COMP, &sc, 1, 0, item.first);
        feed(sc);
        EXPECT_EQ(s_setCurrentArg, item.second) << item.first;

        uint8_t index = 0xff;
        EXPECT_TRUE(mavMissionItemToWaypointIndex(item.first, &index));
        EXPECT_EQ(index, item.second);
    }

    s_setCurrentArg = -1;
    sent.clear();
    mavlink_message_t sc;
    mavlink_msg_mission_set_current_pack(GCS_SYS, GCS_COMP, &sc, 1, 0, 6);
    feed(sc);
    EXPECT_EQ(s_setCurrentArg, -1);
    mavlink_mission_ack_t ack;
    mavlink_msg_mission_ack_decode(lastOfType(MAVLINK_MSG_ID_MISSION_ACK), &ack);
    EXPECT_EQ(ack.type, MAV_MISSION_ERROR);
    uint8_t index;
    EXPECT_FALSE(mavMissionItemToWaypointIndex(6, &index));
}

class MavlinkMissionNumberingTest : public MavlinkMissionSpeedTest {
protected:
    // Speed items a download would not give: -1, a repeated speed and one at the end.
    // Stored: A, B, C at 4 m/s, D at 4 m/s; canonically A B speed C D, 5 items.
    std::vector<mavlink_mission_item_int_t> nonCanonicalItems() {
        std::vector<mavlink_mission_item_int_t> items = {
            waypointItem(1, 1),     // 0: A
            speedItem(-1.0f),       // 1: no change
            waypointItem(2, 2),     // 2: B
            speedItem(4.0f),        // 3
            waypointItem(3, 3),     // 4: C
            speedItem(4.0f),        // 5: the speed in effect
            waypointItem(4, 4),     // 6: D
            speedItem(6.0f),        // 7: nothing follows
        };
        for (uint16_t seq = 0; seq < items.size(); seq++) {
            items[seq].seq = seq;
        }
        return items;
    }

    int setCurrent(uint16_t seq) {
        s_setCurrentArg = -1;
        mavlink_message_t sc;
        mavlink_msg_mission_set_current_pack(GCS_SYS, GCS_COMP, &sc, 1, 0, seq);
        feed(sc);
        return s_setCurrentArg;
    }
};

// The seqs a GCS uploaded keep naming the waypoints it uploaded them for.
TEST_F(MavlinkMissionNumberingTest, AnUploadKeepsItsNumbering)
{
    const mavlink_mission_ack_t ack = upload(nonCanonicalItems());
    ASSERT_EQ(ack.type, MAV_MISSION_ACCEPTED);
    ASSERT_EQ(flightPlanConfig()->waypointCount, 4);

    s_navActive = true;
    s_navState = FP_NAV_TARGETING;
    s_navIndex = 2;
    EXPECT_EQ(current().total, 8);
    EXPECT_EQ(current().seq, 4);
    s_navIndex = 3;
    EXPECT_EQ(current().seq, 6);
    EXPECT_EQ(current().mission_id, ack.opaque_id);

    sent.clear();
    s_reachedListener(1);
    mavMissionUpdate(0);
    mavlink_mission_item_reached_t mr;
    mavlink_msg_mission_item_reached_decode(lastOfType(MAVLINK_MSG_ID_MISSION_ITEM_REACHED), &mr);
    EXPECT_EQ(mr.seq, 2);

    EXPECT_EQ(setCurrent(1), 1);
    EXPECT_EQ(setCurrent(4), 2);
    EXPECT_EQ(setCurrent(5), 3);
    EXPECT_EQ(setCurrent(6), 3);
    EXPECT_EQ(setCurrent(7), -1);   // leads no waypoint
    uint8_t index;
    EXPECT_FALSE(mavMissionItemToWaypointIndex(7, &index));
}

// A download gives the uploaded items at their seqs, with the speeds that are flown, and uploads
// back as the same plan.
TEST_F(MavlinkMissionNumberingTest, ADownloadGivesTheUploadedNumbering)
{
    const uint32_t id = upload(nonCanonicalItems()).opaque_id;
    s_navActive = false;

    const auto items = download();
    ASSERT_EQ(items.size(), 8u);
    const auto uploaded = nonCanonicalItems();
    for (unsigned seq = 0; seq < items.size(); seq++) {
        EXPECT_EQ(items[seq].command, uploaded[seq].command) << seq;
        EXPECT_EQ(items[seq].x, uploaded[seq].x) << seq;
    }
    EXPECT_FLOAT_EQ(items[1].param2, -2.0f);    // B flies the default
    EXPECT_FLOAT_EQ(items[3].param2, 4.0f);
    EXPECT_FLOAT_EQ(items[5].param2, 4.0f);
    EXPECT_FLOAT_EQ(items[7].param2, -2.0f);

    const flightPlanConfig_t stored = *flightPlanConfig();
    const mavlink_mission_ack_t ack = upload(items);
    EXPECT_EQ(ack.type, MAV_MISSION_ACCEPTED);
    EXPECT_EQ(ack.opaque_id, id);
    EXPECT_EQ(0, memcmp(&stored, flightPlanConfig(), sizeof(stored)));
}

// The kept numbering is the uploaded plan's: a change to the plan, or a reboot that forgets it,
// gives the canonical numbering under another id.
TEST_F(MavlinkMissionNumberingTest, TheNumberingGoesWithThePlan)
{
    const uint32_t id = upload(nonCanonicalItems()).opaque_id;
    s_navActive = false;

    flightPlanConfigMutable()->waypoints[0].altitude += 100;    // by CLI
    EXPECT_EQ(current().total, 5);
    EXPECT_NE(current().mission_id, id);
    flightPlanConfigMutable()->waypoints[0].altitude -= 100;
    EXPECT_EQ(current().total, 8);
    EXPECT_EQ(current().mission_id, id);

    reboot();
    EXPECT_EQ(current().total, 5);
    EXPECT_NE(current().mission_id, id);
    EXPECT_NE(current().mission_id, 0u);
}

// On a shared port, the telemetry link closes and opens again with the telemetry switch or an arm.
TEST_F(MavlinkMissionNumberingTest, TheNumberingOutlastsALinkThatOpensAgain)
{
    const uint32_t id = upload(nonCanonicalItems()).opaque_id;

    mavMissionInit();
    EXPECT_EQ(current().total, 8);
    EXPECT_EQ(current().mission_id, id);
    EXPECT_EQ(setCurrent(4), 2);
}

TEST_F(MavlinkMissionNumberingTest, AFailedUploadKeepsTheNumbering)
{
    const uint32_t id = upload(nonCanonicalItems()).opaque_id;

    std::vector<mavlink_mission_item_int_t> items = { waypointItem(9, 9), speedItem(0.0f) };
    items[1].seq = 1;
    EXPECT_EQ(upload(items).type, MAV_MISSION_INVALID_PARAM2);
    EXPECT_EQ(current().total, 8);
    EXPECT_EQ(current().mission_id, id);
}

// A canonical upload keeps no numbering of its own, so its id is the plan's and outlasts a reboot.
TEST_F(MavlinkMissionNumberingTest, ACanonicalUploadKeepsThePlanId)
{
    storeSpeedPlan();
    const uint32_t storedId = current().mission_id;
    const auto items = download();
    EXPECT_EQ(upload(items).opaque_id, storedId);
    reboot();
    EXPECT_EQ(current().mission_id, storedId);
}

TEST_F(MavlinkMissionNumberingTest, ClearingForgetsTheNumbering)
{
    const auto items = nonCanonicalItems();
    const uint32_t id = upload(items).opaque_id;
    const flightPlanConfig_t stored = *flightPlanConfig();

    mavlink_message_t clear;
    mavlink_msg_mission_clear_all_pack(GCS_SYS, GCS_COMP, &clear, 1, 0, MAV_MISSION_TYPE_MISSION);
    feed(clear);
    EXPECT_EQ(current().total, UINT16_MAX);     // no mission; 0 would be "not supported"

    *flightPlanConfigMutable() = stored;    // the same plan again, by CLI
    EXPECT_EQ(current().total, 5);
    EXPECT_NE(current().mission_id, id);
}

// A speed item ahead of the first waypoint, and a -1 "no change" between two:
// both are dropped from the stored plan, and the seqs still name the waypoints
// they were uploaded for.
TEST_F(MavlinkMissionNumberingTest, LeadingAndNoChangeSpeedItemsKeepTheNumbering)
{
    std::vector<mavlink_mission_item_int_t> items = {
        speedItem(5.0f),        // 0
        waypointItem(1, 1),     // 1: A
        speedItem(-1.0f),       // 2: no change
        waypointItem(2, 2),     // 3: B
        waypointItem(3, 3),     // 4: C
    };
    for (uint16_t seq = 0; seq < items.size(); seq++) {
        items[seq].seq = seq;
    }
    ASSERT_EQ(upload(items).type, MAV_MISSION_ACCEPTED);
    ASSERT_EQ(flightPlanConfig()->waypointCount, 3);

    EXPECT_EQ(setCurrent(1), 0);
    EXPECT_EQ(setCurrent(3), 1);
    EXPECT_EQ(setCurrent(4), 2);
    uint8_t index;
    ASSERT_TRUE(mavMissionItemToWaypointIndex(4, &index));
    EXPECT_EQ(index, 2);

    s_navActive = false;
    const auto downloaded = download();
    ASSERT_EQ(downloaded.size(), items.size());
    for (unsigned seq = 0; seq < downloaded.size(); seq++) {
        EXPECT_EQ(downloaded[seq].command, items[seq].command) << seq;
        EXPECT_EQ(downloaded[seq].x, items[seq].x) << seq;
    }
}

TEST_F(MavlinkMissionTest, RequestListFollowsMavlinkSysid)
{
    mavlinkGcsConfigMutable()->fcSysid = 7;
    mavlink_message_t list;
    mavlink_msg_mission_request_list_pack(GCS_SYS, GCS_COMP, &list, 1, 0, MAV_MISSION_TYPE_MISSION);
    feed(list);
    EXPECT_EQ(countOfType(MAVLINK_MSG_ID_MISSION_COUNT), 0);
    mavlink_msg_mission_request_list_pack(GCS_SYS, GCS_COMP, &list, 7, 0, MAV_MISSION_TYPE_MISSION);
    feed(list);
    EXPECT_EQ(countOfType(MAVLINK_MSG_ID_MISSION_COUNT), 1);
}
