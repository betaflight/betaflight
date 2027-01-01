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

// Compiles the telemetry_mavlink_unittest.cc tests with ENABLE_FLIGHT_PLAN, and adds the guided ones.
#include "telemetry_mavlink_unittest.cc"

extern "C" {
    #include "fc/rc_controls.h"
    #include "pg/autopilot.h"
    #include "pg/flight_plan.h"
    #include "pg/gps.h"

    PG_REGISTER(autopilotConfig_t, autopilotConfig, PG_AUTOPILOT, 0);
    PG_REGISTER(gpsConfig_t, gpsConfig, PG_GPS_CONFIG, 0);
    PG_REGISTER(flightPlanConfig_t, flightPlanConfig, PG_FLIGHT_PLAN_CONFIG, 0);

    static bool navActive;
    static flightPlanNavState_e navState;
    static bool navGuided;
    static bool navTakingOff;
    static bool navGuidedLanding;
    static std::vector<waypoint_t> guidedPlan;
    static float guidedRadiusM;
    static bool guidedAccepted;
    static int cancelCalls;
    static int leaveCalls;
    static int resumeCalls;
    static bool resumeResult;
    static int startIndex;
    static bool startResult;
    static int speedOverrideCmS;
    static bool altitudeAvailable;

    bool flightPlanNavIsActive(void) { return navActive; }
    flightPlanNavState_e flightPlanNavGetState(void) { return navState; }
    bool flightPlanNavIsGuided(void) { return navGuided; }
    bool flightPlanNavIsTakingOff(void) { return navTakingOff; }
    bool flightPlanNavIsGuidedLanding(void) { return navGuidedLanding; }
    bool flightPlanNavSetGuidedPlan(const waypoint_t *waypoints, uint8_t count, float orbitRadiusM)
    {
        if (!guidedAccepted) {
            return false;
        }
        guidedPlan.assign(waypoints, waypoints + count);
        guidedRadiusM = orbitRadiusM;
        return true;
    }
    void flightPlanNavCancelGuided(void) { cancelCalls++; }
    void flightPlanNavLeaveGuided(void) { leaveCalls++; }
    bool flightPlanNavResumeMission(void)
    {
        resumeCalls++;
        return resumeResult;
    }
    bool flightPlanNavStartMission(uint8_t index)
    {
        startIndex = index;
        return startResult;
    }
    static int continueCalls;
    bool flightPlanNavContinueMission(void)
    {
        continueCalls++;
        return startResult;
    }
    static uint8_t missionIndex;
    uint8_t flightPlanNavGetMissionIndex(void) { return missionIndex; }
    static uint8_t missionRevision;
    uint8_t flightPlanNavGetMissionRevision(void) { return missionRevision; }
    static bool navFlyingMission;
    bool flightPlanNavIsFlyingMission(void) { return navFlyingMission; }

    // The mission protocol, as far as the commands reach it. Mission items here: a
    // DO_CHANGE_SPEED item leads each waypoint, so waypoint index = item seq / 2.
    void mavMissionInit(void) {}
    bool mavMissionHandleMessage(const mavlink_message_t *) { return false; }
    void mavMissionUpdate(timeMs_t) {}
    void mavMissionSendCurrent(void) {}
    void mavMissionSaveIfDisarmed(void) {}
    static int setCurrentCalls;
    static int32_t setCurrentSeq;
    static bool setCurrentReset;
    uint8_t mavMissionSetCurrent(int32_t seq, bool reset)
    {
        setCurrentCalls++;
        setCurrentSeq = seq;
        setCurrentReset = reset;
        return MAV_RESULT_ACCEPTED;
    }
    static unsigned missionItemCount = 20;
    uint16_t mavMissionItemCount(void) { return missionItemCount; }
    bool mavMissionItemToWaypointIndex(uint16_t seq, uint8_t *index)
    {
        if (seq >= missionItemCount) {
            return false;
        }
        *index = seq / 2;
        return true;
    }
    static bool missionTakesOff;
    static int32_t missionTakeoffAltCm;
    static int takeoffCheckIndex;
    static int firstTakeoffCheckIndex;
    bool flightPlanNavMissionTakeoffAltitude(uint8_t index, int32_t *altCm)
    {
        if (firstTakeoffCheckIndex < 0) {
            firstTakeoffCheckIndex = index;
        }
        takeoffCheckIndex = index;
        *altCm = missionTakeoffAltCm;
        return missionTakesOff;
    }
    void flightPlanNavSetSpeedOverride(uint16_t speedCmS) { speedOverrideCmS = speedCmS; }
    uint16_t flightPlanNavGuidedOrbitPeriodDs(uint16_t, float) { return 200; }
    bool isAltitudeAvailable(void) { return altitudeAvailable; }

    static bool altitudeControl;
    static bool positionControl;
    bool autopilotAltitudeControlAvailable(void) { return altitudeControl; }
    bool autopilotPositionControlAvailable(void) { return positionControl; }
    static bool positionReady = true;
    bool posHoldReady(void) { return positionReady; }
    bool mavlinkGetNextQueueMessage(mavlink_message_t *, timeMs_t *) { return false; }
    void mavlinkRxHandleManualControl(const mavlink_message_t *) {}
    static throttleStatus_e throttleStatus;
    throttleStatus_e calculateThrottleStatus(void) { return throttleStatus; }
    static bool headingRequired;
    bool positionEstimatorIsHeadingRequired(void) { return headingRequired; }
    static bool compassCalibrated;
    bool compassEnabledAndCalibrated(void) { return compassCalibrated; }
    void setThrottleRaised(void) { throttleRaised = true; }
    static bool failsafeRecoverable;
    bool failsafeCanRecover(void) { return failsafeRecoverable; }
    static bool navMayReplace;
    bool flightPlanNavMayReplacePlan(void) { return navMayReplace; }
    uint8_t gnssGetMinSats(void) { return 8; }
}

#define HERE_LAT -335000001
#define HERE_LON 1512500001
#define HERE_ALT_CM 4250

static void resetFlightPlanMocks(void)
{
    navActive = false;
    navState = FP_NAV_IDLE;
    navGuided = false;
    navTakingOff = false;
    navGuidedLanding = false;
}

static int32_t deg1e7(float deg)
{
    return lround((double)deg * 1e7);
}

class MavlinkGuidedTest : public MavlinkTelemetryTest {
protected:
    void SetUp() override
    {
        MavlinkTelemetryTest::SetUp();
        guidedPlan.clear();
        guidedRadiusM = NAN;
        guidedAccepted = true;
        cancelCalls = 0;
        leaveCalls = 0;
        resumeCalls = 0;
        resumeResult = false;
        startIndex = -1;
        startResult = true;
        continueCalls = 0;
        missionIndex = 0;
        missionRevision = 0;
        navFlyingMission = false;
        flightPlanConfigMutable()->waypointCount = 10;
        setCurrentCalls = 0;
        missionTakesOff = false;
        takeoffCheckIndex = -1;
        firstTakeoffCheckIndex = -1;
        missionItemCount = 20;
        missionTakeoffAltCm = HERE_ALT_CM + 1000;
        speedOverrideCmS = -1;
        altitudeAvailable = true;
        altitudeControl = true;
        positionControl = true;
        positionReady = true;
        throttleStatus = THROTTLE_LOW;
        headingRequired = false;
        compassCalibrated = false;
        failsafeRecoverable = true;
        navMayReplace = true;
        autopilotConfigMutable()->hoverThrottle = 1275;

        ENABLE_ARMING_FLAG(ARMED);
        throttleRaised = true;
        sensorMask = SENSOR_ACC;
        ENABLE_STATE(GPS_FIX);
        gpsSol.llh.lat = HERE_LAT;
        gpsSol.llh.lon = HERE_LON;
        gpsSol.llh.altCm = HERE_ALT_CM;
    }

    uint8_t command(uint16_t cmd, float p1 = 0, float p2 = 0, float p3 = 0, float p4 = 0,
        float p5 = NAN, float p6 = NAN, float p7 = NAN)
    {
        sent.clear();
        commandLong(cmd, p1, p2, p3, p4, p5, p6, p7);
        return lastAck().result;
    }

    void expectGuided(uint8_t type, int32_t lat, int32_t lon, int32_t altCm)
    {
        ASSERT_EQ(guidedPlan.size(), 1u);
        EXPECT_EQ(guidedPlan[0].type, type);
        EXPECT_EQ(guidedPlan[0].latitude, lat);
        EXPECT_EQ(guidedPlan[0].longitude, lon);
        EXPECT_EQ(guidedPlan[0].altitude, altCm);
        EXPECT_EQ(overrideMask, 1u << BOXAUTOPILOT);
    }

    void lockGcs()
    {
        mavlink_message_t msg;
        gcsHeartbeat(&msg, GCS_SYS, GCS_COMP, MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID);
        feed(&msg);
    }

    void flyGuided()
    {
        ENABLE_FLIGHT_MODE(AUTOPILOT_MODE);
        navActive = true;
        navGuided = true;
    }
};

TEST_F(MavlinkGuidedTest, GuidedModeHoldsWhereTheCraftIs)
{
    setMode(MODE_GUIDED);
    EXPECT_EQ(lastAck().result, MAV_RESULT_ACCEPTED);
    ASSERT_NO_FATAL_FAILURE(expectGuided(WAYPOINT_TYPE_HOLD, HERE_LAT, HERE_LON, HERE_ALT_CM));
    EXPECT_EQ(guidedPlan[0].duration, UINT16_MAX);
    EXPECT_EQ(guidedPlan[0].pattern, WAYPOINT_PATTERN_NONE);
}

TEST_F(MavlinkGuidedTest, GuidedModeNeedsTheCraftReadyToFly)
{
    setMode(MODE_POS_HOLD);
    const uint32_t before = overrideMask;

    throttleRaised = false;
    setMode(MODE_GUIDED);
    EXPECT_EQ(lastAck().result, MAV_RESULT_TEMPORARILY_REJECTED);

    throttleRaised = true;
    DISABLE_STATE(GPS_FIX);
    setMode(MODE_GUIDED);
    EXPECT_EQ(lastAck().result, MAV_RESULT_TEMPORARILY_REJECTED);

    ENABLE_STATE(GPS_FIX);
    altitudeAvailable = false;
    setMode(MODE_GUIDED);
    EXPECT_EQ(lastAck().result, MAV_RESULT_TEMPORARILY_REJECTED);

    altitudeAvailable = true;
    guidedAccepted = false;
    setMode(MODE_GUIDED);
    EXPECT_EQ(lastAck().result, MAV_RESULT_TEMPORARILY_REJECTED);

    EXPECT_TRUE(guidedPlan.empty());
    EXPECT_EQ(overrideMask, before);
}

TEST_F(MavlinkGuidedTest, LandModeLandsWhereTheCraftIs)
{
    setMode(MODE_LAND);
    EXPECT_EQ(lastAck().result, MAV_RESULT_ACCEPTED);
    expectGuided(WAYPOINT_TYPE_LAND, HERE_LAT, HERE_LON, HERE_ALT_CM);

    guidedPlan.clear();
    EXPECT_EQ(ackResultFor(MAV_CMD_DO_SET_STANDARD_MODE, MAV_STANDARD_MODE_LAND), MAV_RESULT_ACCEPTED);
    expectGuided(WAYPOINT_TYPE_LAND, HERE_LAT, HERE_LON, HERE_ALT_CM);
}

TEST_F(MavlinkGuidedTest, TakeoffModeIsNotSelectable)
{
    setMode(MODE_TAKEOFF);
    EXPECT_EQ(lastAck().result, MAV_RESULT_DENIED);
    EXPECT_EQ(ackResultFor(MAV_CMD_DO_SET_STANDARD_MODE, MAV_STANDARD_MODE_TAKEOFF), MAV_RESULT_FAILED);
    EXPECT_TRUE(guidedPlan.empty());
}

TEST_F(MavlinkGuidedTest, AutopilotModeHandsAGuidedPlanBackToTheMission)
{
    setMode(MODE_AUTOPILOT);
    EXPECT_EQ(leaveCalls, 1);
    EXPECT_EQ(cancelCalls, 0);

    setMode(MODE_POS_HOLD);
    setMode(MODE_ACRO);
    EXPECT_EQ(ackResultFor(MAV_CMD_NAV_RETURN_TO_LAUNCH), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(leaveCalls, 1);
    EXPECT_EQ(cancelCalls, 3);
}

TEST_F(MavlinkGuidedTest, HeartbeatReportsGuidedTakeoffAndLand)
{
    ENABLE_FLIGHT_MODE(AUTOPILOT_MODE);
    mavlink_heartbeat_t hb = heartbeat();
    EXPECT_EQ(hb.custom_mode, (uint32_t)MODE_AUTOPILOT);
    EXPECT_TRUE(hb.base_mode & MAV_MODE_FLAG_AUTO_ENABLED);

    navGuided = true;
    hb = heartbeat();
    EXPECT_EQ(hb.custom_mode, (uint32_t)MODE_GUIDED);
    EXPECT_TRUE(hb.base_mode & MAV_MODE_FLAG_GUIDED_ENABLED);
    EXPECT_FALSE(hb.base_mode & MAV_MODE_FLAG_AUTO_ENABLED);

    navTakingOff = true;
    EXPECT_EQ(heartbeat().custom_mode, (uint32_t)MODE_TAKEOFF);

    navTakingOff = false;
    navGuidedLanding = true;
    hb = heartbeat();
    EXPECT_EQ(hb.custom_mode, (uint32_t)MODE_LAND);
    EXPECT_TRUE(hb.base_mode & MAV_MODE_FLAG_GUIDED_ENABLED);

    navGuided = false;      // a wing's geofence landing
    EXPECT_EQ(heartbeat().custom_mode, (uint32_t)MODE_LAND);
}

TEST_F(MavlinkGuidedTest, PauseReportsHoldUntilAnotherGuidedCommand)
{
    flyGuided();
    EXPECT_EQ(heartbeat().custom_mode, (uint32_t)MODE_GUIDED);

    EXPECT_EQ(command(MAV_CMD_DO_PAUSE_CONTINUE, 0), MAV_RESULT_ACCEPTED);
    mavlink_heartbeat_t hb = heartbeat();
    EXPECT_EQ(hb.custom_mode, (uint32_t)MODE_HOLD);
    EXPECT_TRUE(hb.base_mode & MAV_MODE_FLAG_GUIDED_ENABLED);
    EXPECT_FALSE(hb.base_mode & MAV_MODE_FLAG_AUTO_ENABLED);

    EXPECT_EQ(command(MAV_CMD_DO_REPOSITION, -1, MAV_DO_REPOSITION_FLAGS_CHANGE_MODE, 0, NAN, -33.6f, 151.3f, 60.0f), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(heartbeat().custom_mode, (uint32_t)MODE_GUIDED);
}

TEST_F(MavlinkGuidedTest, HoldModeHoldsWhereTheCraftIs)
{
    setMode(MODE_HOLD);
    EXPECT_EQ(lastAck().result, MAV_RESULT_ACCEPTED);
    expectGuided(WAYPOINT_TYPE_HOLD, HERE_LAT, HERE_LON, HERE_ALT_CM);
    flyGuided();
    EXPECT_EQ(heartbeat().custom_mode, (uint32_t)MODE_HOLD);

    setMode(MODE_GUIDED);
    EXPECT_EQ(lastAck().result, MAV_RESULT_ACCEPTED);
    EXPECT_EQ(heartbeat().custom_mode, (uint32_t)MODE_GUIDED);
}

TEST_F(MavlinkGuidedTest, HoldNeedsTheCraftAirborne)
{
    throttleRaised = false;
    setMode(MODE_HOLD);
    EXPECT_EQ(lastAck().result, MAV_RESULT_TEMPORARILY_REJECTED);
    EXPECT_EQ(command(MAV_CMD_DO_PAUSE_CONTINUE, 0), MAV_RESULT_TEMPORARILY_REJECTED);
    EXPECT_TRUE(guidedPlan.empty());
}

TEST_F(MavlinkGuidedTest, RejectedGuidedCommandKeepsHold)
{
    flyGuided();
    EXPECT_EQ(command(MAV_CMD_DO_PAUSE_CONTINUE, 0), MAV_RESULT_ACCEPTED);
    guidedAccepted = false;
    EXPECT_EQ(command(MAV_CMD_DO_REPOSITION, -1, MAV_DO_REPOSITION_FLAGS_CHANGE_MODE, 0, NAN, -33.6f, 151.3f, 60.0f), MAV_RESULT_TEMPORARILY_REJECTED);
    EXPECT_EQ(heartbeat().custom_mode, (uint32_t)MODE_HOLD);
}

TEST_F(MavlinkGuidedTest, NavLandFliesToThePointAtItsHeightAndLands)
{
    EXPECT_EQ(command(MAV_CMD_NAV_LAND, 0, 0, 0, NAN, -33.6f, 151.3f, 10.0f), MAV_RESULT_ACCEPTED);
    expectGuided(WAYPOINT_TYPE_LAND, deg1e7(-33.6f), deg1e7(151.3f), HERE_ALT_CM);

    guidedPlan.clear();
    EXPECT_EQ(command(MAV_CMD_NAV_LAND), MAV_RESULT_ACCEPTED);
    expectGuided(WAYPOINT_TYPE_LAND, HERE_LAT, HERE_LON, HERE_ALT_CM);

    guidedPlan.clear();
    EXPECT_EQ(command(MAV_CMD_NAV_LAND, 0, 0, 0, NAN, 95.0f, 151.3f), MAV_RESULT_DENIED);
    EXPECT_TRUE(guidedPlan.empty());
}

TEST_F(MavlinkGuidedTest, RepositionNeedsChangeModeUnlessAlreadyGuided)
{
    EXPECT_EQ(command(MAV_CMD_DO_REPOSITION, -1, 0, 0, NAN, -33.6f, 151.3f, 60.0f), MAV_RESULT_DENIED);
    EXPECT_TRUE(guidedPlan.empty());

    EXPECT_EQ(command(MAV_CMD_DO_REPOSITION, -1, MAV_DO_REPOSITION_FLAGS_CHANGE_MODE, 0, NAN, -33.6f, 151.3f, 60.0f), MAV_RESULT_ACCEPTED);
    expectGuided(WAYPOINT_TYPE_HOLD, deg1e7(-33.6f), deg1e7(151.3f), 6000);
    EXPECT_EQ(speedOverrideCmS, -1);

    flyGuided();
    guidedPlan.clear();
    EXPECT_EQ(command(MAV_CMD_DO_REPOSITION, 5.0f, 0, 0, NAN, -33.6f, 151.3f, 60.0f), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(guidedPlan.size(), 1u);
    EXPECT_EQ(speedOverrideCmS, 500);
}

// A speed that is not a finite speed above 0 sets no speed override.
TEST_F(MavlinkGuidedTest, RepositionTakesOnlyAFiniteSpeed)
{
    for (float speed : { (float)NAN, (float)INFINITY }) {
        speedOverrideCmS = -1;
        EXPECT_EQ(command(MAV_CMD_DO_REPOSITION, speed, MAV_DO_REPOSITION_FLAGS_CHANGE_MODE, 0, NAN, -33.6f, 151.3f, 60.0f), MAV_RESULT_ACCEPTED) << speed;
        EXPECT_EQ(speedOverrideCmS, -1) << speed;
    }
}

TEST_F(MavlinkGuidedTest, RepositionWithoutAPositionHoldsHere)
{
    sent.clear();
    commandInt(MAV_CMD_DO_REPOSITION, -1, INT32_MAX, INT32_MAX, NAN, MAV_DO_REPOSITION_FLAGS_CHANGE_MODE);
    EXPECT_EQ(lastAck().result, MAV_RESULT_ACCEPTED);
    expectGuided(WAYPOINT_TYPE_HOLD, HERE_LAT, HERE_LON, HERE_ALT_CM);
}

TEST_F(MavlinkGuidedTest, AnInfinitePositionIsDeniedNotHere)
{
    EXPECT_EQ(command(MAV_CMD_DO_REPOSITION, -1, MAV_DO_REPOSITION_FLAGS_CHANGE_MODE, 0, NAN, INFINITY, 151.3f, 60.0f), MAV_RESULT_DENIED);
    EXPECT_EQ(command(MAV_CMD_DO_REPOSITION, -1, MAV_DO_REPOSITION_FLAGS_CHANGE_MODE, 0, NAN, -33.6f, -INFINITY, 60.0f), MAV_RESULT_DENIED);
    EXPECT_EQ(command(MAV_CMD_DO_REPOSITION, -1, MAV_DO_REPOSITION_FLAGS_CHANGE_MODE, 0, NAN, INFINITY, NAN, NAN), MAV_RESULT_DENIED);
    EXPECT_EQ(command(MAV_CMD_DO_REPOSITION, -1, MAV_DO_REPOSITION_FLAGS_CHANGE_MODE, 0, NAN, NAN, -INFINITY, NAN), MAV_RESULT_DENIED);
    EXPECT_EQ(command(MAV_CMD_DO_REPOSITION, -1, MAV_DO_REPOSITION_FLAGS_CHANGE_MODE, 0, NAN, -33.6f, NAN, NAN), MAV_RESULT_DENIED);
    EXPECT_TRUE(guidedPlan.empty());
}

TEST_F(MavlinkGuidedTest, ABadPositionStaysDeniedWithoutAHome)
{
    sent.clear();
    commandInt(MAV_CMD_DO_REPOSITION, -1, 900000001, 1513000000, 20.0f, MAV_DO_REPOSITION_FLAGS_CHANGE_MODE, MAV_FRAME_GLOBAL_RELATIVE_ALT_INT);
    EXPECT_EQ(lastAck().result, MAV_RESULT_DENIED);

    sent.clear();
    commandInt(MAV_CMD_DO_REPOSITION, -1, -336000000, 1513000000, 20.0f, MAV_DO_REPOSITION_FLAGS_CHANGE_MODE, MAV_FRAME_GLOBAL_RELATIVE_ALT_INT);
    EXPECT_EQ(lastAck().result, MAV_RESULT_TEMPORARILY_REJECTED);
    EXPECT_TRUE(guidedPlan.empty());
}

TEST_F(MavlinkGuidedTest, AZeroPositionMeansHere)
{
    EXPECT_EQ(command(MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0), MAV_RESULT_ACCEPTED);
    expectGuided(WAYPOINT_TYPE_LAND, HERE_LAT, HERE_LON, HERE_ALT_CM);

    guidedPlan.clear();
    sent.clear();
    commandInt(MAV_CMD_DO_REPOSITION, -1, 0, 0, NAN, MAV_DO_REPOSITION_FLAGS_CHANGE_MODE);
    EXPECT_EQ(lastAck().result, MAV_RESULT_ACCEPTED);
    expectGuided(WAYPOINT_TYPE_HOLD, HERE_LAT, HERE_LON, HERE_ALT_CM);

    guidedPlan.clear();
    EXPECT_EQ(command(MAV_CMD_DO_REPOSITION, -1, MAV_DO_REPOSITION_FLAGS_CHANGE_MODE, 0, NAN, 0.0001f, 0, 60.0f), MAV_RESULT_ACCEPTED);
    expectGuided(WAYPOINT_TYPE_HOLD, 1000, 0, 6000);
}

TEST_F(MavlinkGuidedTest, PauseHoldsHereAndContinueResumesTheMission)
{
    EXPECT_EQ(command(MAV_CMD_DO_PAUSE_CONTINUE, 0), MAV_RESULT_ACCEPTED);
    expectGuided(WAYPOINT_TYPE_HOLD, HERE_LAT, HERE_LON, HERE_ALT_CM);

    EXPECT_EQ(command(MAV_CMD_DO_PAUSE_CONTINUE, 1), MAV_RESULT_DENIED);
    resumeResult = true;
    EXPECT_EQ(command(MAV_CMD_DO_PAUSE_CONTINUE, 1), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(resumeCalls, 2);

    EXPECT_EQ(command(MAV_CMD_DO_PAUSE_CONTINUE, 2), MAV_RESULT_DENIED);
}

TEST_F(MavlinkGuidedTest, SetMissionCurrentDecodesTheItemAndTheReset)
{
    const uint32_t before = overrideMask;

    EXPECT_EQ(command(MAV_CMD_DO_SET_MISSION_CURRENT, 4), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(setCurrentSeq, 4);
    EXPECT_FALSE(setCurrentReset);

    EXPECT_EQ(command(MAV_CMD_DO_SET_MISSION_CURRENT, -1, 1), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(setCurrentSeq, -1);
    EXPECT_TRUE(setCurrentReset);

    EXPECT_EQ(setCurrentCalls, 2);
    EXPECT_EQ(overrideMask, before);    // it does not select the mission mode
}

TEST_F(MavlinkGuidedTest, SetMissionCurrentDeniesInvalidParams)
{
    EXPECT_EQ(command(MAV_CMD_DO_SET_MISSION_CURRENT, -2), MAV_RESULT_DENIED);
    EXPECT_EQ(command(MAV_CMD_DO_SET_MISSION_CURRENT, NAN), MAV_RESULT_DENIED);
    EXPECT_EQ(command(MAV_CMD_DO_SET_MISSION_CURRENT, 3.5f), MAV_RESULT_DENIED);
    EXPECT_EQ(command(MAV_CMD_DO_SET_MISSION_CURRENT, 0, 2), MAV_RESULT_DENIED);
    EXPECT_EQ(command(MAV_CMD_DO_SET_MISSION_CURRENT, 0, 0.5f), MAV_RESULT_DENIED);
    EXPECT_EQ(command(MAV_CMD_DO_SET_MISSION_CURRENT, 0, NAN), MAV_RESULT_DENIED);
    EXPECT_EQ(setCurrentCalls, 0);
}

TEST_F(MavlinkGuidedTest, MissionStartStartsAtTheFirstItem)
{
    throttleRaised = false;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 2), MAV_RESULT_TEMPORARILY_REJECTED);
    EXPECT_EQ(startIndex, -1);

    throttleRaised = true;
    startResult = false;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 2), MAV_RESULT_DENIED);
    EXPECT_EQ(overrideMask, 0u);

    startResult = true;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 4), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(startIndex, 2);
    EXPECT_EQ(overrideMask, 1u << BOXAUTOPILOT);
}

// The first item is a mission item seq: speed items are not stored waypoints.
TEST_F(MavlinkGuidedTest, MissionStartMapsTheFirstItemToItsWaypoint)
{
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 7), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(startIndex, 3);

    startIndex = -1;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 20), MAV_RESULT_DENIED);
    EXPECT_EQ(startIndex, -1);

    // A seq is not limited to the range of a waypoint index
    missionItemCount = 400;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 300), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(startIndex, 150);
    missionItemCount = 20;
}

// The mission is flown to its end: the last item is the mission's last, or 0
// for the whole mission.
TEST_F(MavlinkGuidedTest, MissionStartRunsToTheLastItem)
{
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 4, 19), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(startIndex, 2);

    startIndex = -1;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 4, 0), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(startIndex, 2);

    startIndex = -1;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 4, 10), MAV_RESULT_DENIED);
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 4, 20), MAV_RESULT_DENIED);
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 4, -1), MAV_RESULT_DENIED);
    EXPECT_EQ(startIndex, -1);
}

// 0 is the default of the specification: resume at the current item.
TEST_F(MavlinkGuidedTest, MissionStartResumesAtTheCurrentItem)
{
    missionIndex = 3;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(continueCalls, 1);
    EXPECT_EQ(startIndex, -1);
    EXPECT_EQ(overrideMask, 1u << BOXAUTOPILOT);
}

TEST_F(MavlinkGuidedTest, MissionStartWithMinusOneRestartsAtTheFirstItem)
{
    missionIndex = 3;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, -1), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(startIndex, 0);
    EXPECT_EQ(continueCalls, 0);
}

TEST_F(MavlinkGuidedTest, MissionStartDeniesInvalidParams)
{
    for (float first : { -2.0f, -0.5f, 0.5f, 2.5f, (float)NAN, (float)INFINITY }) {
        EXPECT_EQ(command(MAV_CMD_MISSION_START, first), MAV_RESULT_DENIED) << first;
    }
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0, 0.5f), MAV_RESULT_DENIED);
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0, NAN), MAV_RESULT_DENIED);
    EXPECT_EQ(startIndex, -1);
    EXPECT_EQ(continueCalls, 0);
}

TEST_F(MavlinkGuidedTest, MissionStartWithoutAMissionFails)
{
    missionItemCount = 0;
    for (float first : { 0.0f, -1.0f, 4.0f }) {
        EXPECT_EQ(command(MAV_CMD_MISSION_START, first), MAV_RESULT_FAILED) << first;
    }
    EXPECT_EQ(startIndex, -1);
    EXPECT_EQ(continueCalls, 0);
    EXPECT_EQ(overrideMask, 0u);
}

TEST_F(MavlinkGuidedTest, MissionStartWhileTheMissionRunsHasNoEffect)
{
    navFlyingMission = true;
    navState = FP_NAV_TARGETING;
    for (float first : { 0.0f, -1.0f, 4.0f }) {
        EXPECT_EQ(command(MAV_CMD_MISSION_START, first), MAV_RESULT_ACCEPTED) << first;
    }
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 20), MAV_RESULT_DENIED);
    EXPECT_EQ(startIndex, -1);
    EXPECT_EQ(continueCalls, 0);
    EXPECT_EQ(overrideMask, 0u);
}

// The navigation reports an aborted mission as flying, but it only holds position.
TEST_F(MavlinkGuidedTest, MissionStartContinuesAnAbortedMission)
{
    navFlyingMission = true;
    navState = FP_NAV_ABORTED;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(continueCalls, 1);
}

TEST_F(MavlinkGuidedTest, MissionStartInAFailsafeIsNotARepeat)
{
    navFlyingMission = true;
    navState = FP_NAV_TARGETING;
    failsafeActive = true;
    lockGcs();
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(recoveryRequests, 1);
    EXPECT_EQ(continueCalls, 1);
}

TEST_F(MavlinkGuidedTest, AMissionThatTakesOffStartsFromTheGround)
{
    throttleRaised = false;
    missionTakesOff = true;
    ENABLE_STATE(GPS_FIX_HOME);

    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(startIndex, 0);
    EXPECT_EQ(overrideMask, 1u << BOXAUTOPILOT);
    EXPECT_TRUE(throttleRaised);
}

TEST_F(MavlinkGuidedTest, AnAirborneStartOfAMissionThatTakesOffSkipsTheTakeoffChecks)
{
    missionTakesOff = true;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, -1), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(startIndex, 0);
    EXPECT_EQ(takeoffCheckIndex, -1);
}

TEST_F(MavlinkGuidedTest, AGroundMissionStartNeedsTheTakeoffChecks)
{
    throttleRaised = false;
    missionTakesOff = true;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_TEMPORARILY_REJECTED);

    ENABLE_STATE(GPS_FIX_HOME);
    autopilotConfigMutable()->hoverThrottle = 0;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_DENIED);

    autopilotConfigMutable()->hoverThrottle = 1275;
    DISABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_TEMPORARILY_REJECTED);

    EXPECT_EQ(startIndex, -1);
    EXPECT_EQ(overrideMask, 0u);
    EXPECT_FALSE(throttleRaised);
}

TEST_F(MavlinkGuidedTest, AGroundMissionStartNeedsATakeoffThatClimbs)
{
    throttleRaised = false;
    missionTakesOff = true;
    ENABLE_STATE(GPS_FIX_HOME);
    missionTakeoffAltCm = HERE_ALT_CM + 50;

    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_DENIED);
    EXPECT_EQ(startIndex, -1);
    EXPECT_FALSE(throttleRaised);
}

TEST_F(MavlinkGuidedTest, AGroundMissionStartThatFailsLeavesTheThrottleLatch)
{
    throttleRaised = false;
    missionTakesOff = true;
    ENABLE_STATE(GPS_FIX_HOME);
    startResult = false;

    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_DENIED);
    EXPECT_FALSE(throttleRaised);
    EXPECT_EQ(overrideMask, 0u);
}

// The takeoff check and the start use the same waypoint: the first item is a
// mission item seq, and a speed item leads the TAKEOFF.
TEST_F(MavlinkGuidedTest, AGroundMissionStartChecksTheTakeoffOfTheMappedWaypoint)
{
    throttleRaised = false;
    missionTakesOff = true;
    ENABLE_STATE(GPS_FIX_HOME);

    EXPECT_EQ(command(MAV_CMD_MISSION_START, 2), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(firstTakeoffCheckIndex, 1);
    EXPECT_EQ(takeoffCheckIndex, 1);
    EXPECT_EQ(startIndex, 1);
    EXPECT_TRUE(throttleRaised);

    // A seq above 255 is mapped, not truncated
    throttleRaised = false;
    missionItemCount = 400;
    firstTakeoffCheckIndex = -1;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 300), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(firstTakeoffCheckIndex, 150);
    EXPECT_EQ(takeoffCheckIndex, 150);
    EXPECT_EQ(startIndex, 150);
}

// A seq that is not in the mission is denied before the takeoff check.
TEST_F(MavlinkGuidedTest, AGroundMissionStartOfAnUnknownItemIsDenied)
{
    throttleRaised = false;
    missionTakesOff = true;
    ENABLE_STATE(GPS_FIX_HOME);

    EXPECT_EQ(command(MAV_CMD_MISSION_START, 20), MAV_RESULT_DENIED);
    EXPECT_EQ(takeoffCheckIndex, -1);
    EXPECT_EQ(startIndex, -1);
    EXPECT_FALSE(throttleRaised);
}

TEST_F(MavlinkGuidedTest, GuidedCommandFromTheGcsEndsAFailsafe)
{
    failsafeActive = true;
    lockGcs();

    EXPECT_EQ(command(MAV_CMD_NAV_LAND), MAV_RESULT_ACCEPTED);
    expectGuided(WAYPOINT_TYPE_LAND, HERE_LAT, HERE_LON, HERE_ALT_CM);
    EXPECT_EQ(recoveryRequests, 1);
}

TEST_F(MavlinkGuidedTest, GuidedCommandDuringAFailsafeNeedsTheGcsAndAFailsafeThatCanEnd)
{
    failsafeActive = true;
    EXPECT_EQ(command(MAV_CMD_NAV_LAND), MAV_RESULT_TEMPORARILY_REJECTED);

    lockGcs();
    failsafeRecoverable = false;
    EXPECT_EQ(command(MAV_CMD_NAV_LAND), MAV_RESULT_TEMPORARILY_REJECTED);
    setMode(MODE_GUIDED);
    EXPECT_EQ(lastAck().result, MAV_RESULT_TEMPORARILY_REJECTED);

    EXPECT_TRUE(guidedPlan.empty());
    EXPECT_EQ(recoveryRequests, 0);
    EXPECT_EQ(overrideMask, 0u);
}

TEST_F(MavlinkGuidedTest, MissionStartFromTheGcsEndsAFailsafe)
{
    failsafeActive = true;
    lockGcs();
    failsafeRecoverable = false;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 1), MAV_RESULT_TEMPORARILY_REJECTED);
    EXPECT_EQ(startIndex, -1);

    failsafeRecoverable = true;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 2), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(startIndex, 1);
    EXPECT_EQ(recoveryRequests, 1);
    EXPECT_EQ(overrideMask, 1u << BOXAUTOPILOT);
}

TEST_F(MavlinkGuidedTest, NoTakeOverWhileTheRescueHasNoHeading)
{
    navMayReplace = false;
    EXPECT_EQ(command(MAV_CMD_NAV_LAND), MAV_RESULT_TEMPORARILY_REJECTED);
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 1), MAV_RESULT_TEMPORARILY_REJECTED);
    EXPECT_TRUE(guidedPlan.empty());
    EXPECT_EQ(startIndex, -1);
    EXPECT_EQ(overrideMask, 0u);
}

TEST_F(MavlinkGuidedTest, ChangeSpeedSetsTheOverride)
{
    EXPECT_EQ(command(MAV_CMD_DO_CHANGE_SPEED, SPEED_TYPE_GROUNDSPEED, 4.0f), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(speedOverrideCmS, 400);

    speedOverrideCmS = -1;
    EXPECT_EQ(command(MAV_CMD_DO_CHANGE_SPEED, SPEED_TYPE_GROUNDSPEED, -1.0f), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(speedOverrideCmS, -1);

    EXPECT_EQ(command(MAV_CMD_DO_CHANGE_SPEED, SPEED_TYPE_GROUNDSPEED, -2.0f), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(speedOverrideCmS, 0);

    EXPECT_EQ(command(MAV_CMD_DO_CHANGE_SPEED, SPEED_TYPE_GROUNDSPEED, 0.0f), MAV_RESULT_DENIED);
    EXPECT_EQ(command(MAV_CMD_DO_CHANGE_SPEED, SPEED_TYPE_GROUNDSPEED, NAN), MAV_RESULT_DENIED);

    DISABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(command(MAV_CMD_DO_CHANGE_SPEED, SPEED_TYPE_GROUNDSPEED, 4.0f), MAV_RESULT_TEMPORARILY_REJECTED);
}

TEST_F(MavlinkGuidedTest, ChangeSpeedTakesOnlyHorizontalSpeeds)
{
    EXPECT_EQ(command(MAV_CMD_DO_CHANGE_SPEED, SPEED_TYPE_CLIMB_SPEED, 4.0f), MAV_RESULT_DENIED);
    EXPECT_EQ(command(MAV_CMD_DO_CHANGE_SPEED, SPEED_TYPE_DESCENT_SPEED, 4.0f), MAV_RESULT_DENIED);
    EXPECT_EQ(speedOverrideCmS, -1);

    EXPECT_EQ(command(MAV_CMD_DO_CHANGE_SPEED, SPEED_TYPE_AIRSPEED, 4.0f), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(speedOverrideCmS, 400);
}

// common.xml gives the speed -1 (no change) and -2 (default) only: other
// negative speeds are refused, as a speed of 0 is.
TEST_F(MavlinkGuidedTest, ChangeSpeedRefusesOtherNegativeSpeeds)
{
    for (float speed : { -0.5f, -1.5f, -3.0f, -100.0f }) {
        EXPECT_EQ(command(MAV_CMD_DO_CHANGE_SPEED, SPEED_TYPE_GROUNDSPEED, speed), MAV_RESULT_DENIED) << speed;
    }
    EXPECT_EQ(speedOverrideCmS, -1);
}

// A NaN speed is no speed: it is refused, not taken as "no change" or "default".
TEST_F(MavlinkGuidedTest, ChangeSpeedRefusesANanSpeed)
{
    EXPECT_EQ(command(MAV_CMD_DO_CHANGE_SPEED, SPEED_TYPE_GROUNDSPEED, floatNan()), MAV_RESULT_DENIED);
    EXPECT_EQ(command(MAV_CMD_DO_CHANGE_SPEED, SPEED_TYPE_GROUNDSPEED, (float)INFINITY), MAV_RESULT_DENIED);
    EXPECT_EQ(speedOverrideCmS, -1);
}

// Betaflight sets no throttle: a throttle change is refused, not ignored.
TEST_F(MavlinkGuidedTest, ChangeSpeedRefusesAThrottleChange)
{
    for (float throttle : { 50.0f, 100.0f, -3.0f, (float)NAN }) {
        EXPECT_EQ(command(MAV_CMD_DO_CHANGE_SPEED, SPEED_TYPE_GROUNDSPEED, 4.0f, throttle), MAV_RESULT_DENIED) << throttle;
    }
    EXPECT_EQ(speedOverrideCmS, -1);

    for (float throttle : { -1.0f, -2.0f, 0.0f }) {
        speedOverrideCmS = -1;
        EXPECT_EQ(command(MAV_CMD_DO_CHANGE_SPEED, SPEED_TYPE_GROUNDSPEED, 4.0f, throttle), MAV_RESULT_ACCEPTED) << throttle;
        EXPECT_EQ(speedOverrideCmS, 400) << throttle;
    }
}

// The speed type is a SPEED_TYPE value, not a value rounded down to one.
TEST_F(MavlinkGuidedTest, ChangeSpeedTakesOnlyWholeSpeedTypes)
{
    EXPECT_EQ(command(MAV_CMD_DO_CHANGE_SPEED, 0.7f, 4.0f), MAV_RESULT_DENIED);
    EXPECT_EQ(command(MAV_CMD_DO_CHANGE_SPEED, NAN, 4.0f), MAV_RESULT_DENIED);
    EXPECT_EQ(speedOverrideCmS, -1);
}

// The command rounds the speed as a mission item does: 2.349 m/s is 235 cm/s.
TEST_F(MavlinkGuidedTest, ChangeSpeedRoundsAsAMissionItemDoes)
{
    EXPECT_EQ(command(MAV_CMD_DO_CHANGE_SPEED, SPEED_TYPE_GROUNDSPEED, 2.349f), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(speedOverrideCmS, 235);
}

TEST_F(MavlinkGuidedTest, OrbitFliesAGuidedOrbit)
{
    EXPECT_EQ(command(MAV_CMD_DO_ORBIT, 25.0f, 3.0f, 0, 4.0f * M_PIf, -33.6f, 151.3f, 60.0f), MAV_RESULT_ACCEPTED);
    ASSERT_NO_FATAL_FAILURE(expectGuided(WAYPOINT_TYPE_HOLD, deg1e7(-33.6f), deg1e7(151.3f), 6000));
    EXPECT_EQ(guidedPlan[0].pattern, WAYPOINT_PATTERN_ORBIT);
    EXPECT_EQ(guidedPlan[0].speed, 300);
    EXPECT_EQ(guidedPlan[0].duration, 400);
    EXPECT_FLOAT_EQ(guidedRadiusM, 25.0f);

    EXPECT_EQ(command(MAV_CMD_DO_ORBIT, -25.0f, NAN, 0, NAN), MAV_RESULT_ACCEPTED);
    ASSERT_NO_FATAL_FAILURE(expectGuided(WAYPOINT_TYPE_HOLD, HERE_LAT, HERE_LON, HERE_ALT_CM));
    EXPECT_EQ(guidedPlan[0].speed, 0);
    EXPECT_EQ(guidedPlan[0].duration, UINT16_MAX);
    EXPECT_FLOAT_EQ(guidedRadiusM, -25.0f);

    EXPECT_EQ(command(MAV_CMD_DO_ORBIT, NAN, NAN, 0, 0), MAV_RESULT_ACCEPTED);
    EXPECT_FLOAT_EQ(guidedRadiusM, 0.0f);

    // An infinite speed is no speed: the orbit flies the default speed
    EXPECT_EQ(command(MAV_CMD_DO_ORBIT, 25.0f, INFINITY, 0, 0), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(guidedPlan[0].speed, 0);

    guidedPlan.clear();
    EXPECT_EQ(command(MAV_CMD_DO_ORBIT, 0.5f), MAV_RESULT_DENIED);
    EXPECT_EQ(command(MAV_CMD_DO_ORBIT, 25.0f, NAN, 0, -1.0f), MAV_RESULT_DENIED);
    EXPECT_TRUE(guidedPlan.empty());
}

TEST_F(MavlinkGuidedTest, TakeoffClimbsFromTheGroundAndHolds)
{
    throttleRaised = false;
    ENABLE_STATE(GPS_FIX_HOME);

    EXPECT_EQ(command(MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, NAN, NAN, (HERE_ALT_CM + 1000) / 100.0f), MAV_RESULT_ACCEPTED);
    ASSERT_EQ(guidedPlan.size(), 2u);
    EXPECT_EQ(guidedPlan[0].type, WAYPOINT_TYPE_TAKEOFF);
    EXPECT_EQ(guidedPlan[1].type, WAYPOINT_TYPE_HOLD);
    EXPECT_EQ(guidedPlan[1].duration, UINT16_MAX);
    for (const waypoint_t &wp : guidedPlan) {
        EXPECT_EQ(wp.latitude, HERE_LAT);
        EXPECT_EQ(wp.longitude, HERE_LON);
        EXPECT_EQ(wp.altitude, HERE_ALT_CM + 1000);
    }
    EXPECT_EQ(overrideMask, 1u << BOXAUTOPILOT);
    EXPECT_TRUE(throttleRaised);
}

TEST_F(MavlinkGuidedTest, TakeoffNeedsATargetAtLeastAMetreUp)
{
    throttleRaised = false;
    ENABLE_STATE(GPS_FIX_HOME);

    EXPECT_EQ(command(MAV_CMD_NAV_TAKEOFF), MAV_RESULT_DENIED);
    EXPECT_EQ(command(MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, NAN, NAN, (HERE_ALT_CM + 50) / 100.0f), MAV_RESULT_DENIED);
    EXPECT_TRUE(guidedPlan.empty());
    EXPECT_FALSE(throttleRaised);
    EXPECT_EQ(overrideMask, 0u);
}

TEST_F(MavlinkGuidedTest, TakeoffWaitsUntilTheCraftCanFlyItself)
{
    const float targetM = (HERE_ALT_CM + 1000) / 100.0f;
    throttleRaised = false;

    EXPECT_EQ(command(MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, NAN, NAN, targetM), MAV_RESULT_TEMPORARILY_REJECTED);
    ENABLE_STATE(GPS_FIX_HOME);
    DISABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(command(MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, NAN, NAN, targetM), MAV_RESULT_TEMPORARILY_REJECTED);
    ENABLE_ARMING_FLAG(ARMED);
    altitudeAvailable = false;
    EXPECT_EQ(command(MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, NAN, NAN, targetM), MAV_RESULT_TEMPORARILY_REJECTED);
    altitudeAvailable = true;
    positionReady = false;
    EXPECT_EQ(command(MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, NAN, NAN, targetM), MAV_RESULT_TEMPORARILY_REJECTED);
    positionReady = true;
    positionControl = false;
    EXPECT_EQ(command(MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, NAN, NAN, targetM), MAV_RESULT_DENIED);
    positionControl = true;
    autopilotConfigMutable()->hoverThrottle = 0;
    EXPECT_EQ(command(MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, NAN, NAN, targetM), MAV_RESULT_DENIED);
    // a value below the lowest fixed hover throttle is not a hover throttle either
    autopilotConfigMutable()->hoverThrottle = AUTOPILOT_HOVER_THROTTLE_FIXED_MIN - 1;
    EXPECT_EQ(command(MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, NAN, NAN, targetM), MAV_RESULT_DENIED);
    autopilotConfigMutable()->hoverThrottle = 1275;
    guidedAccepted = false;
    EXPECT_EQ(command(MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, NAN, NAN, targetM), MAV_RESULT_TEMPORARILY_REJECTED);

    EXPECT_TRUE(guidedPlan.empty());
    EXPECT_FALSE(throttleRaised);
    EXPECT_EQ(overrideMask, 0u);
}

class MavlinkGroundStartTest : public MavlinkGuidedTest {
protected:
    void SetUp() override
    {
        MavlinkGuidedTest::SetUp();
        DISABLE_ARMING_FLAG(ARMED);
        throttleRaised = false;
        gpsSol.numSat = 8;
        tryArmSucceeds = true;
    }

    uint8_t takeoff()
    {
        return command(MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, NAN, NAN, (HERE_ALT_CM + 1000) / 100.0f);
    }

    uint8_t arm(uint8_t sysid = GCS_SYS)
    {
        sent.clear();
        mavlink_message_t msg;
        mavlink_msg_command_long_pack(sysid, GCS_COMP, &msg, 1, 1, MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0);
        feed(&msg);
        return lastAck().result;
    }

    // MISSION_START and then the arm, as QGroundControl sends them
    uint8_t startMission()
    {
        missionTakesOff = true;
        EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_ACCEPTED);
        return arm();
    }

    void expectRequestCancelled(const char *reason)
    {
        EXPECT_EQ(lastStatusText(), std::string("Mission cancelled: ") + reason);
        DISABLE_ARMING_FLAG(ARMED);
        EXPECT_EQ(arm(), MAV_RESULT_ACCEPTED);
        tick(100);
        EXPECT_EQ(startIndex, -1);
        EXPECT_EQ(overrideMask & (1u << BOXAUTOPILOT), 0u);
        EXPECT_FALSE(throttleRaised);
    }

    std::string lastStatusText()
    {
        const mavlink_message_t *m = lastOf(MAVLINK_MSG_ID_STATUSTEXT);
        if (!m) {
            return "";
        }
        mavlink_statustext_t st;
        mavlink_msg_statustext_decode(m, &st);
        return std::string(st.text, strnlen(st.text, sizeof(st.text)));
    }
};

TEST_F(MavlinkGroundStartTest, TakeoffArmsThenClimbsOnceThePositionIsValid)
{
    positionReady = false;
    EXPECT_EQ(takeoff(), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(tryArmCalls, 1);
    EXPECT_TRUE(ARMING_FLAG(ARMED));
    tick(100);
    EXPECT_TRUE(guidedPlan.empty());
    EXPECT_FALSE(throttleRaised);

    positionReady = true;
    tick(100);
    ASSERT_EQ(guidedPlan.size(), 2u);
    EXPECT_EQ(guidedPlan[0].type, WAYPOINT_TYPE_TAKEOFF);
    EXPECT_EQ(guidedPlan[0].altitude, HERE_ALT_CM + 1000);
    EXPECT_EQ(overrideMask, 1u << BOXAUTOPILOT);
    EXPECT_TRUE(throttleRaised);
    EXPECT_EQ(disarmCalls, 0);
}

TEST_F(MavlinkGroundStartTest, TakeoffWithNoPositionAfterArmingDisarms)
{
    positionReady = false;
    EXPECT_EQ(takeoff(), MAV_RESULT_ACCEPTED);
    tick(4900);
    EXPECT_EQ(disarmCalls, 0);
    sent.clear();
    tick(200);
    EXPECT_EQ(disarmCalls, 1);
    EXPECT_FALSE(ARMING_FLAG(ARMED));
    EXPECT_TRUE(guidedPlan.empty());
    const mavlink_message_t *m = lastOf(MAVLINK_MSG_ID_STATUSTEXT);
    ASSERT_NE(m, nullptr);
    mavlink_statustext_t st;
    mavlink_msg_statustext_decode(m, &st);
    EXPECT_EQ(std::string(st.text, strnlen(st.text, sizeof(st.text))), "Takeoff aborted: no position");
}

TEST_F(MavlinkGroundStartTest, RepeatedTakeoffWhileWaitingIsAccepted)
{
    positionReady = false;
    EXPECT_EQ(takeoff(), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(takeoff(), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(tryArmCalls, 1);
}

TEST_F(MavlinkGroundStartTest, AModeChangeWhileWaitingCancelsTheTakeoff)
{
    positionReady = false;
    EXPECT_EQ(takeoff(), MAV_RESULT_ACCEPTED);
    setMode(MODE_ANGLE);
    EXPECT_EQ(lastAck().result, MAV_RESULT_ACCEPTED);
    positionReady = true;
    tick(100);
    EXPECT_TRUE(guidedPlan.empty());
    EXPECT_FALSE(throttleRaised);
    EXPECT_TRUE(ARMING_FLAG(ARMED));
}

TEST_F(MavlinkGroundStartTest, ADisarmWhileWaitingCancelsTheTakeoff)
{
    positionReady = false;
    EXPECT_EQ(takeoff(), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(command(MAV_CMD_COMPONENT_ARM_DISARM, 0), MAV_RESULT_ACCEPTED);
    positionReady = true;
    tryArmCalls = 0;
    tick(100);
    EXPECT_TRUE(guidedPlan.empty());
    EXPECT_FALSE(ARMING_FLAG(ARMED));
    EXPECT_EQ(tryArmCalls, 0);
}

TEST_F(MavlinkGroundStartTest, TakeoffDoesNotArmWithoutTheSatsToSetHome)
{
    gpsSol.numSat = 7;
    EXPECT_EQ(takeoff(), MAV_RESULT_TEMPORARILY_REJECTED);
    EXPECT_EQ(lastStatusText(), "Takeoff denied: no home position");
    DISABLE_STATE(GPS_FIX);
    gpsSol.numSat = 8;
    EXPECT_EQ(takeoff(), MAV_RESULT_TEMPORARILY_REJECTED);
    EXPECT_EQ(lastStatusText(), "Takeoff denied: no GPS fix");
    EXPECT_EQ(tryArmCalls, 0);
    EXPECT_FALSE(ARMING_FLAG(ARMED));
}

TEST_F(MavlinkGroundStartTest, TakeoffDoesNotArmWhileArmingIsDisabled)
{
    armingDisableFlags = ARMING_DISABLED_THROTTLE;
    EXPECT_EQ(takeoff(), MAV_RESULT_TEMPORARILY_REJECTED);
    EXPECT_EQ(tryArmCalls, 0);
    tick(100);
    EXPECT_TRUE(guidedPlan.empty());
}

TEST_F(MavlinkGroundStartTest, TakeoffThatCannotArmStaysOnTheGround)
{
    tryArmSucceeds = false;
    EXPECT_EQ(takeoff(), MAV_RESULT_TEMPORARILY_REJECTED);
    EXPECT_EQ(tryArmCalls, 1);
    tick(100);
    EXPECT_TRUE(guidedPlan.empty());
    EXPECT_FALSE(throttleRaised);
    EXPECT_EQ(overrideMask, 0u);
}

TEST_F(MavlinkGroundStartTest, TakeoffThatCannotStartDisarms)
{
    guidedAccepted = false;
    EXPECT_EQ(takeoff(), MAV_RESULT_ACCEPTED);
    tick(100);
    EXPECT_EQ(disarmCalls, 1);
    EXPECT_FALSE(ARMING_FLAG(ARMED));
    EXPECT_FALSE(throttleRaised);
}

TEST_F(MavlinkGroundStartTest, MissionStartDoesNotArm)
{
    missionTakesOff = true;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(lastStatusText(), "Mission ready: arm to start");
    tick(1000);
    EXPECT_EQ(tryArmCalls, 0);
    EXPECT_FALSE(ARMING_FLAG(ARMED));
    EXPECT_EQ(startIndex, -1);
    EXPECT_EQ(overrideMask, 0u);
    EXPECT_FALSE(throttleRaised);
    EXPECT_FALSE(mavlinkMissionStartPending());    // an upload stays possible
}

TEST_F(MavlinkGroundStartTest, TheArmCommandStartsTheRequestedMission)
{
    missionTakesOff = true;
    positionReady = false;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_ACCEPTED);
    tick(20000);
    EXPECT_EQ(arm(), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(tryArmCalls, 1);
    EXPECT_TRUE(ARMING_FLAG(ARMED));
    tick(100);
    EXPECT_EQ(startIndex, -1);

    positionReady = true;
    tick(100);
    EXPECT_EQ(startIndex, 0);
    EXPECT_EQ(overrideMask, 1u << BOXAUTOPILOT);
    EXPECT_TRUE(throttleRaised);
}

TEST_F(MavlinkGroundStartTest, TheRequestStartsAtTheChosenItem)
{
    missionTakesOff = true;
    missionIndex = 4;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(arm(), MAV_RESULT_ACCEPTED);
    tick(100);
    EXPECT_EQ(startIndex, 4);

    disarm(DISARM_REASON_SERIAL_COMMAND);
    throttleRaised = false;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, -1), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(arm(), MAV_RESULT_ACCEPTED);
    tick(100);
    EXPECT_EQ(startIndex, 0);
}

// With a ground station as the only control link, the sticks are neutral and
// only a mode that flies itself may arm.
TEST_F(MavlinkGroundStartTest, TheRequestArmsOnGcsNeutralSticks)
{
    sticksGcsNeutral = true;
    missionTakesOff = true;
    EXPECT_EQ(arm(), MAV_RESULT_TEMPORARILY_REJECTED);
    EXPECT_EQ(startMission(), MAV_RESULT_ACCEPTED);
    tick(100);
    EXPECT_EQ(startIndex, 0);
}

TEST_F(MavlinkGroundStartTest, AnArmWithTheSwitchDoesNotStartTheRequestedMission)
{
    missionTakesOff = true;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_ACCEPTED);
    ENABLE_ARMING_FLAG(ARMED);
    // An arm command that comes before the next update does not start it either
    EXPECT_EQ(arm(), MAV_RESULT_ACCEPTED);
    tick(100);
    EXPECT_TRUE(ARMING_FLAG(ARMED));
    EXPECT_EQ(startIndex, -1);
    ASSERT_NO_FATAL_FAILURE(expectRequestCancelled("armed elsewhere"));
}

TEST_F(MavlinkGroundStartTest, AnArmFromAnotherGroundStationDoesNotStartTheRequestedMission)
{
    missionTakesOff = true;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(arm(GCS_SYS - 1), MAV_RESULT_ACCEPTED);
    tick(100);
    EXPECT_EQ(startIndex, -1);
    expectRequestCancelled("armed elsewhere");
}

TEST_F(MavlinkGroundStartTest, TheRequestEndsAfterThirtySeconds)
{
    missionTakesOff = true;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_ACCEPTED);
    tick(29900);
    EXPECT_NE(lastStatusText(), "Mission cancelled: not armed in time");
    tick(200);
    expectRequestCancelled("not armed in time");
}

// The arm itself checks the request: it can come before the next update.
TEST_F(MavlinkGroundStartTest, AnArmAfterTheTimeoutDoesNotStartTheMission)
{
    missionTakesOff = true;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_ACCEPTED);
    advanceMs(30100);
    EXPECT_EQ(arm(), MAV_RESULT_ACCEPTED);
    tick(100);
    EXPECT_EQ(startIndex, -1);
}

TEST_F(MavlinkGroundStartTest, AMissionChangeCancelsTheRequest)
{
    missionTakesOff = true;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_ACCEPTED);
    missionRevision++;
    tick(100);
    expectRequestCancelled("mission changed");
}

TEST_F(MavlinkGroundStartTest, AModeChangeFromTheRadioCancelsTheRequest)
{
    missionTakesOff = true;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_ACCEPTED);
    ENABLE_FLIGHT_MODE(ANGLE_MODE);
    tick(100);
    expectRequestCancelled("mode changed");
}

TEST_F(MavlinkGroundStartTest, AModeChangeFromTheGcsCancelsTheRequest)
{
    missionTakesOff = true;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_ACCEPTED);
    sent.clear();
    setMode(MODE_ANGLE);
    expectRequestCancelled("mode changed");
}

TEST_F(MavlinkGroundStartTest, ADisarmCommandCancelsTheRequest)
{
    missionTakesOff = true;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(command(MAV_CMD_COMPONENT_ARM_DISARM, 0), MAV_RESULT_ACCEPTED);
    expectRequestCancelled("disarmed");
}

TEST_F(MavlinkGroundStartTest, ALostGcsLinkCancelsTheRequest)
{
    lockGcs();
    missionTakesOff = true;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_ACCEPTED);
    tick(2900);
    lockGcs();
    tick(2900);
    EXPECT_NE(lastStatusText(), "Mission cancelled: link lost");
    tick(200);
    expectRequestCancelled("link lost");
}

TEST_F(MavlinkGroundStartTest, ARefusedMissionStartLeavesNoRequest)
{
    missionTakesOff = true;
    armingDisableFlags = ARMING_DISABLED_THROTTLE;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_TEMPORARILY_REJECTED);
    armingDisableFlags = (armingDisableFlags_e)0;
    DISABLE_STATE(GPS_FIX);
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_TEMPORARILY_REJECTED);
    EXPECT_EQ(lastStatusText(), "Mission denied: no GPS fix");
    ENABLE_STATE(GPS_FIX);
    EXPECT_EQ(arm(), MAV_RESULT_ACCEPTED);
    tick(100);
    EXPECT_EQ(startIndex, -1);
}

// The checks run again: the craft had up to 30 s to lose its GPS fix.
TEST_F(MavlinkGroundStartTest, TheArmChecksTheRequestedMissionAgain)
{
    missionTakesOff = true;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_ACCEPTED);
    DISABLE_STATE(GPS_FIX);
    EXPECT_EQ(arm(), MAV_RESULT_TEMPORARILY_REJECTED);
    EXPECT_EQ(lastStatusText(), "Mission denied: no GPS fix");
    EXPECT_FALSE(ARMING_FLAG(ARMED));

    ENABLE_STATE(GPS_FIX);
    EXPECT_EQ(arm(), MAV_RESULT_ACCEPTED);
    tick(100);
    EXPECT_EQ(startIndex, 0);
}

TEST_F(MavlinkGroundStartTest, ATakeoffReplacesTheRequest)
{
    missionTakesOff = true;
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(takeoff(), MAV_RESULT_ACCEPTED);
    tick(100);
    EXPECT_EQ(guidedPlan.size(), 2u);
    EXPECT_EQ(startIndex, -1);
    EXPECT_EQ(disarmCalls, 0);
    EXPECT_NE(lastStatusText(), "Mission cancelled: armed elsewhere");
}

// A refused command changes nothing: the takeoff goes on.
TEST_F(MavlinkGroundStartTest, AMissionStartDuringAPendingTakeoffIsRefused)
{
    missionTakesOff = true;
    positionReady = false;
    EXPECT_EQ(takeoff(), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_TEMPORARILY_REJECTED);
    EXPECT_EQ(lastStatusText(), "Mission denied: takeoff underway");
    positionReady = true;
    tick(100);
    EXPECT_EQ(guidedPlan.size(), 2u);
    EXPECT_EQ(startIndex, -1);
    EXPECT_TRUE(ARMING_FLAG(ARMED));
}

TEST_F(MavlinkGroundStartTest, RelativeTakeoffWithNoHomeClimbsAboveHere)
{
    DISABLE_STATE(GPS_FIX_HOME);
    sent.clear();
    commandInt(MAV_CMD_NAV_TAKEOFF, 0, INT32_MAX, INT32_MAX, 10.0f, 0, MAV_FRAME_GLOBAL_RELATIVE_ALT_INT);
    EXPECT_EQ(lastAck().result, MAV_RESULT_ACCEPTED);
    EXPECT_TRUE(ARMING_FLAG(ARMED));
    tick(100);
    ASSERT_EQ(guidedPlan.size(), 2u);
    EXPECT_EQ(guidedPlan[0].altitude, HERE_ALT_CM + 1000);
}

TEST_F(MavlinkGroundStartTest, RelativeTakeoffKeepsAHomeThatArmingKeeps)
{
    ENABLE_STATE(GPS_FIX_HOME);
    GPS_home_llh.altCm = HERE_ALT_CM - 2000;
    gpsConfigMutable()->gps_set_home_point_once = true;
    sent.clear();
    commandInt(MAV_CMD_NAV_TAKEOFF, 0, INT32_MAX, INT32_MAX, 30.0f, 0, MAV_FRAME_GLOBAL_RELATIVE_ALT_INT);
    EXPECT_EQ(lastAck().result, MAV_RESULT_ACCEPTED);
    tick(100);
    ASSERT_EQ(guidedPlan.size(), 2u);
    EXPECT_EQ(guidedPlan[0].altitude, HERE_ALT_CM + 1000);
    gpsConfigMutable()->gps_set_home_point_once = false;
}

TEST_F(MavlinkGroundStartTest, APilotWhoRaisesTheThrottleWhileWaitingKeepsTheCraft)
{
    positionReady = false;
    EXPECT_EQ(takeoff(), MAV_RESULT_ACCEPTED);
    throttleStatus = THROTTLE_HIGH;
    tick(6000);
    EXPECT_EQ(disarmCalls, 0);
    EXPECT_TRUE(ARMING_FLAG(ARMED));
    positionReady = true;
    tick(100);
    EXPECT_TRUE(guidedPlan.empty());
}

TEST_F(MavlinkGroundStartTest, ClosingTheLinkWithThePilotOnTheThrottleDoesNotDisarm)
{
    positionReady = false;
    EXPECT_EQ(takeoff(), MAV_RESULT_ACCEPTED);
    throttleStatus = THROTTLE_HIGH;
    freeMAVLinkTelemetryPort();
    EXPECT_EQ(disarmCalls, 0);
    EXPECT_TRUE(ARMING_FLAG(ARMED));
}

TEST_F(MavlinkGroundStartTest, AMissionReplacedWhileWaitingIsCheckedAgain)
{
    positionReady = false;
    EXPECT_EQ(startMission(), MAV_RESULT_ACCEPTED);
    missionTakesOff = false;
    positionReady = true;
    sent.clear();
    tick(100);
    EXPECT_EQ(startIndex, -1);
    EXPECT_EQ(overrideMask, 0u);
    EXPECT_FALSE(throttleRaised);
    EXPECT_FALSE(ARMING_FLAG(ARMED));
}

TEST_F(MavlinkGroundStartTest, ADisarmAndArmBeforeTheNextUpdateCancelsTheTakeoff)
{
    positionReady = false;
    EXPECT_EQ(takeoff(), MAV_RESULT_ACCEPTED);
    disarm(DISARM_REASON_SERIAL_COMMAND);
    ENABLE_ARMING_FLAG(ARMED);
    positionReady = true;
    tick(100);
    EXPECT_TRUE(guidedPlan.empty());
    EXPECT_FALSE(throttleRaised);
}

TEST_F(MavlinkGroundStartTest, TakeoffWaitsForTheAltitudeAfterArming)
{
    positionReady = false;
    EXPECT_EQ(takeoff(), MAV_RESULT_ACCEPTED);
    altitudeAvailable = false;
    positionReady = true;
    tick(100);
    EXPECT_TRUE(guidedPlan.empty());
    EXPECT_FALSE(throttleRaised);

    altitudeAvailable = true;
    tick(100);
    EXPECT_EQ(guidedPlan.size(), 2u);
}

TEST_F(MavlinkGroundStartTest, TakeoffWhileArmingIsDisabledRepeatsTheReason)
{
    armingDisableFlags = ARMING_DISABLED_THROTTLE;
    tick(1000);
    sent.clear();
    tick(1000);
    EXPECT_EQ(lastOf(MAVLINK_MSG_ID_STATUSTEXT), nullptr);

    EXPECT_EQ(takeoff(), MAV_RESULT_TEMPORARILY_REJECTED);
    tick(1000);
    EXPECT_EQ(lastStatusText(), "Arming disabled: THROTTLE");
}

TEST_F(MavlinkGroundStartTest, AModeChangeFromTheRadioWhileWaitingCancelsTheTakeoff)
{
    positionReady = false;
    EXPECT_EQ(takeoff(), MAV_RESULT_ACCEPTED);
    ENABLE_FLIGHT_MODE(ANGLE_MODE);
    positionReady = true;
    tick(100);
    EXPECT_TRUE(guidedPlan.empty());
    EXPECT_FALSE(throttleRaised);
    EXPECT_TRUE(ARMING_FLAG(ARMED));
}

TEST_F(MavlinkGroundStartTest, ClosingTheLinkWhileWaitingDisarms)
{
    positionReady = false;
    EXPECT_EQ(takeoff(), MAV_RESULT_ACCEPTED);
    freeMAVLinkTelemetryPort();
    EXPECT_EQ(disarmCalls, 1);
    EXPECT_FALSE(ARMING_FLAG(ARMED));
}

TEST_F(MavlinkGroundStartTest, TheAirmodeLatchAloneDoesNotCancelTheTakeoff)
{
    positionReady = false;
    EXPECT_EQ(takeoff(), MAV_RESULT_ACCEPTED);
    throttleRaised = true;
    tick(100);
    throttleRaised = false;
    positionReady = true;
    tick(100);
    EXPECT_EQ(guidedPlan.size(), 2u);
}

TEST_F(MavlinkGroundStartTest, ARepeatedMissionStartWhileWaitingIsAccepted)
{
    positionReady = false;
    EXPECT_EQ(startMission(), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(lastOf(MAVLINK_MSG_ID_STATUSTEXT), nullptr);
    EXPECT_EQ(tryArmCalls, 1);
    positionReady = true;
    tick(100);
    EXPECT_EQ(startIndex, 0);
}

TEST_F(MavlinkGroundStartTest, ATakeoffDuringAPendingMissionStartCancelsIt)
{
    positionReady = false;
    EXPECT_EQ(startMission(), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(takeoff(), MAV_RESULT_TEMPORARILY_REJECTED);
    EXPECT_EQ(lastStatusText(), "Mission cancelled: new command");
    EXPECT_FALSE(ARMING_FLAG(ARMED));
    positionReady = true;
    tick(100);
    EXPECT_EQ(startIndex, -1);
    EXPECT_TRUE(guidedPlan.empty());
}

TEST_F(MavlinkGroundStartTest, ARepeatedTakeoffWithANewAltitudeUsesIt)
{
    positionReady = false;
    EXPECT_EQ(takeoff(), MAV_RESULT_ACCEPTED);
    EXPECT_EQ(command(MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, NAN, NAN, (HERE_ALT_CM + 2000) / 100.0f), MAV_RESULT_ACCEPTED);
    positionReady = true;
    tick(100);
    ASSERT_EQ(guidedPlan.size(), 2u);
    EXPECT_EQ(guidedPlan[0].altitude, HERE_ALT_CM + 2000);
}

TEST_F(MavlinkGroundStartTest, AGcsModeChangeOnGcsSticksWhileWaitingDisarms)
{
    sticksGcsNeutral = true;
    positionReady = false;
    EXPECT_EQ(takeoff(), MAV_RESULT_ACCEPTED);
    setMode(MODE_ANGLE);
    EXPECT_EQ(lastStatusText(), "Takeoff cancelled: no stick input");
    EXPECT_FALSE(ARMING_FLAG(ARMED));
    EXPECT_EQ(disarmCalls, 1);
}

TEST_F(MavlinkGroundStartTest, ARadioModeChangeOnGcsSticksWhileWaitingDisarms)
{
    sticksGcsNeutral = true;
    positionReady = false;
    EXPECT_EQ(takeoff(), MAV_RESULT_ACCEPTED);
    ENABLE_FLIGHT_MODE(ANGLE_MODE);
    tick(100);
    EXPECT_FALSE(ARMING_FLAG(ARMED));
    EXPECT_EQ(disarmCalls, 1);
}

TEST_F(MavlinkGroundStartTest, TakeoffWithNoCompassIsRefusedBeforeArming)
{
    headingRequired = true;
    EXPECT_EQ(takeoff(), MAV_RESULT_DENIED);
    EXPECT_EQ(lastStatusText(), "Takeoff denied: no heading");
    EXPECT_EQ(tryArmCalls, 0);

    compassCalibrated = true;
    EXPECT_EQ(takeoff(), MAV_RESULT_ACCEPTED);
}

TEST_F(MavlinkGroundStartTest, AMissionStartThatCannotStartSaysMission)
{
    positionReady = false;
    EXPECT_EQ(startMission(), MAV_RESULT_ACCEPTED);
    sent.clear();
    tick(5100);
    EXPECT_EQ(lastStatusText(), "Mission aborted: no position");
}

TEST_F(MavlinkGroundStartTest, MissionThatCannotStartDisarms)
{
    startResult = false;
    EXPECT_EQ(startMission(), MAV_RESULT_ACCEPTED);
    tick(100);
    EXPECT_EQ(disarmCalls, 1);
    EXPECT_FALSE(ARMING_FLAG(ARMED));
}

TEST_F(MavlinkGroundStartTest, MissionThatDoesNotTakeOffDoesNotArm)
{
    EXPECT_EQ(command(MAV_CMD_MISSION_START, 0), MAV_RESULT_TEMPORARILY_REJECTED);
    EXPECT_EQ(lastStatusText(), "Mission denied: no takeoff item");
    EXPECT_EQ(tryArmCalls, 0);
    EXPECT_EQ(startIndex, -1);
}

TEST_F(MavlinkGuidedTest, TakeoffInTheAirGoesToTheHeightAndHolds)
{
    EXPECT_EQ(command(MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, NAN, NAN, (HERE_ALT_CM + 500) / 100.0f), MAV_RESULT_ACCEPTED);
    ASSERT_NO_FATAL_FAILURE(expectGuided(WAYPOINT_TYPE_HOLD, HERE_LAT, HERE_LON, HERE_ALT_CM + 500));
    EXPECT_EQ(guidedPlan[0].duration, UINT16_MAX);
}

TEST_F(MavlinkGuidedTest, RepeatedTakeoffLeavesTheTakeoffUnderway)
{
    const float targetM = (HERE_ALT_CM + 1000) / 100.0f;
    navTakingOff = true;
    navGuided = true;
    EXPECT_EQ(command(MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, NAN, NAN, targetM), MAV_RESULT_ACCEPTED);
    EXPECT_TRUE(guidedPlan.empty());
    EXPECT_EQ(overrideMask, 0u);

    navGuided = false;
    EXPECT_EQ(command(MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, NAN, NAN, targetM), MAV_RESULT_ACCEPTED);
    expectGuided(WAYPOINT_TYPE_HOLD, HERE_LAT, HERE_LON, HERE_ALT_CM + 1000);
}

TEST_F(MavlinkExtendedSysStateTest, TakeoffLegIsTakeoff)
{
    ENABLE_ARMING_FLAG(ARMED);
    throttleRaised = true;
    navTakingOff = true;
    EXPECT_EQ(requestState().landed_state, MAV_LANDED_STATE_TAKEOFF);
    navTakingOff = false;
}
