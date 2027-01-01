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

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#if ENABLE_TELEMETRY_MAVLINK_MISSION

#include "common/crc.h"
#include "common/maths.h"
#include "common/time.h"

#include "drivers/time.h"

#include "config/config.h"

#include "fc/runtime_config.h"

#include "flight/flight_plan_nav.h"
#ifdef USE_WING
#include "flight/autopilot.h"
#endif

#include "io/gps.h"

#include "pg/autopilot.h"
#include "pg/flight_plan.h"

// Pull in the full MAVLink headers before telemetry/mavlink.h so the latter's
// forward-typedef of mavlink_message_t yields to the real (identical) one.
#include "telemetry/mavlink_lib.h"

#include "telemetry/mavlink.h"
#include "telemetry/mavlink_frame.h"
#include "telemetry/mavlink_mission.h"

#define MAVLINK_COMPONENT_ID MAV_COMP_ID_AUTOPILOT1

#define MISSION_UPLOAD_RETRY_MS   1500
#define MISSION_UPLOAD_MAX_RETRY  5
#define MISSION_DOWNLOAD_IDLE_MS  5000

// Mission items in a download: every waypoint, each led by a DO_CHANGE_SPEED
// item at most. Larger uploads are refused up front.
#define MAX_MISSION_ITEMS (2 * MAX_WAYPOINTS)

typedef enum {
    MISSION_IDLE,
    MISSION_RECEIVING,  // sent REQUEST_INT, awaiting MISSION_ITEM_INT
    MISSION_SENDING,    // sent COUNT, awaiting MISSION_REQUEST_INT
} missionState_e;

static struct {
    missionState_e state;
    uint8_t  missionType;       // MAV_MISSION_TYPE of the active transfer
    uint16_t nextSeq;
    uint16_t totalCount;        // mission items in the transfer
    uint8_t  stagedCount;       // waypoints staged by the upload so far
    uint16_t stagedSpeedCmS;    // upload: speed of the waypoints that follow (0 = autopilot max velocity)
    uint8_t  partnerSys;
    uint8_t  partnerComp;
    timeMs_t lastActivityMs;
    uint8_t  retries;
    bool     uploadAccepted;
    uint32_t planId;            // download: the plan's id when COUNT went out; upload: the id it was accepted with
    int16_t  pendingReachedSeq;
} m;

static bool missionSavePending;

// Geofence storage. Accepted and round-tripped to the GCS for display, but NOT
// yet enforced or persisted across reboot — enforcement + a backing PG land in a
// later step. Held in RAM only.
#define MAX_FENCE_POINTS 16
typedef struct {
    uint16_t command;   // MAV_CMD_NAV_FENCE_*
    int32_t  lat;       // 1e7 degrees
    int32_t  lon;       // 1e7 degrees
    float    param1;    // vertex count (polygon) or radius in metres (circle)
} fencePoint_t;

static struct {
    uint8_t count;
    fencePoint_t points[MAX_FENCE_POINTS];
} fenceStore;

// Mission upload staging. Received items are kept here and copied into
// flightPlanConfig only when the full upload is accepted. A failed or
// cancelled upload thus keeps the previous mission, as MAVLink requires.
static waypoint_t stagedWaypoints[MAX_WAYPOINTS];

static mavlink_message_t txMsg;

static bool targetIsUs(uint8_t target_system, uint8_t target_component)
{
    if (target_system && target_system != MAVLINK_SYSTEM_ID) {
        return false;
    }
    if (target_component && target_component != MAVLINK_COMPONENT_ID) {
        return false;
    }
    return true;
}

// During an active transfer, reject any traffic from a sysid/compid that isn't
// the partner we started the session with. Stops a second GCS from interleaving
// into an in-flight upload or download.
static bool senderIsActivePartner(const mavlink_message_t *msg)
{
    return msg->sysid == m.partnerSys && msg->compid == m.partnerComp;
}

// Hash of the stored waypoints; 0 for none.
static uint32_t storedPlanHash(const flightPlanConfig_t *plan)
{
    if (plan->waypointCount == 0) {
        return 0;
    }
    uint32_t id = fnv_update(FNV_OFFSET_BASIS, &plan->waypointCount, sizeof(plan->waypointCount));
    for (unsigned i = 0; i < plan->waypointCount; i++) {
        // Field by field: the struct padding is not part of the plan.
        const waypoint_t *wp = &plan->waypoints[i];
        id = fnv_update(id, &wp->latitude, sizeof(wp->latitude));
        id = fnv_update(id, &wp->longitude, sizeof(wp->longitude));
        id = fnv_update(id, &wp->altitude, sizeof(wp->altitude));
        id = fnv_update(id, &wp->speed, sizeof(wp->speed));
        id = fnv_update(id, &wp->duration, sizeof(wp->duration));
        id = fnv_update(id, &wp->vertRate, sizeof(wp->vertRate));
        id = fnv_update(id, &wp->type, sizeof(wp->type));
        id = fnv_update(id, &wp->pattern, sizeof(wp->pattern));
        id = fnv_update(id, &wp->yawBehaviour, sizeof(wp->yawBehaviour));
    }
    return id ? id : 1;
}

// Mission item numbering. The stored plan keeps no DO_CHANGE_SPEED items, so a
// download numbers the items canonically: a speed item only where the speed of
// a positional waypoint changes. An upload may number them otherwise (a speed
// item that changes nothing, -1 "no change", one ahead of a modifier or at the
// end). Its numbering is kept, in RAM, for as long as the stored plan is the
// one it uploaded, so that the seqs the GCS uploaded keep meaning the same
// waypoints in a download, MISSION_CURRENT, MISSION_ITEM_REACHED, SET_CURRENT
// and MISSION_START.
#define MISSION_ITEM_BITS_BYTES ((MAX_MISSION_ITEMS + 7) / 8)

static struct {
    uint32_t planHash;      // storedPlanHash() of the plan it numbers; 0: none
    uint16_t count;
    uint8_t  speedItems[MISSION_ITEM_BITS_BYTES];   // bit per seq: a DO_CHANGE_SPEED item
} uploadNumbering;

// Speed items of the upload in progress, kept on acceptance.
static uint8_t stagedSpeedItems[MISSION_ITEM_BITS_BYTES];

static bool isSpeedItemBit(const uint8_t *bits, unsigned seq)
{
    return bits[seq / 8] & (1u << (seq % 8));
}

static void setSpeedItemBit(uint8_t *bits, unsigned seq, bool isSpeedItem)
{
    if (isSpeedItem) {
        bits[seq / 8] |= (1u << (seq % 8));
    } else {
        bits[seq / 8] &= ~(1u << (seq % 8));
    }
}

static bool uploadNumberingApplies(uint32_t planHash)
{
    return uploadNumbering.planHash != 0 && uploadNumbering.planHash == planHash;
}

// Id of the stored mission plan: MISSION_CURRENT.mission_id and the opaque_id of
// MISSION_COUNT (download) and MISSION_ACK (upload). A GCS compares it to tell
// whether the plan on the vehicle changed. It is computed from the stored plan
// itself, so an edit through the CLI changes it as an upload does, and from an
// upload's own numbering while that is kept, so the id changes when the
// numbering does (as after a reboot, which forgets it). 0 means no mission.
static uint32_t missionPlanId(void)
{
    const uint32_t hash = storedPlanHash(flightPlanConfig());
    if (!uploadNumberingApplies(hash)) {
        return hash;
    }
    uint32_t id = fnv_update(hash, &uploadNumbering.count, sizeof(uploadNumbering.count));
    id = fnv_update(id, uploadNumbering.speedItems, (uploadNumbering.count + 7) / 8);
    return id ? id : 1;
}

// Only the waypoint mission has a plan id; the RAM-only fence reports none.
static uint32_t planIdOf(uint8_t missionType)
{
    return (missionType == MAV_MISSION_TYPE_MISSION) ? missionPlanId() : 0;
}

static void sendAckWithId(uint8_t partnerSys, uint8_t partnerComp, uint8_t missionType, uint8_t result, uint32_t opaqueId)
{
    mavlink_msg_mission_ack_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &txMsg,
        partnerSys, partnerComp, result, missionType, opaqueId);
    mavlinkSendMessage(&txMsg);
}

static void sendAck(uint8_t partnerSys, uint8_t partnerComp, uint8_t missionType, uint8_t result)
{
    sendAckWithId(partnerSys, partnerComp, missionType, result, 0);
}

// A completed upload reports the id of the plan it stored. A repeat of that ACK keeps the id: the plan
// may have changed since (by CLI), and MISSION_CURRENT reports that.
static void sendUploadAccepted(uint8_t partnerSys, uint8_t partnerComp, uint8_t missionType)
{
    sendAckWithId(partnerSys, partnerComp, missionType, MAV_MISSION_ACCEPTED, m.planId);
}

static void sendRequestInt(uint8_t partnerSys, uint8_t partnerComp, uint8_t missionType, uint16_t seq)
{
    mavlink_msg_mission_request_int_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &txMsg,
        partnerSys, partnerComp, seq, missionType);
    mavlinkSendMessage(&txMsg);
}

static void sendCount(uint8_t partnerSys, uint8_t partnerComp, uint8_t missionType, uint16_t count)
{
    mavlink_msg_mission_count_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &txMsg,
        partnerSys, partnerComp, count, missionType, planIdOf(missionType));
    mavlinkSendMessage(&txMsg);
}

static void abortUpload(uint8_t result)
{
    sendAck(m.partnerSys, m.partnerComp, m.missionType, result);
    m.state = MISSION_IDLE;
}

static void acceptUpload(void)
{
    m.planId = planIdOf(m.missionType);
    sendUploadAccepted(m.partnerSys, m.partnerComp, m.missionType);
    m.state = MISSION_IDLE;
    m.uploadAccepted = true;
}

// A GCS that misses the final ACK sends the last item again
static bool isRepeatOfAcceptedLastItem(const mavlink_message_t *msg, const mavlink_mission_item_int_t *it)
{
    return m.state == MISSION_IDLE && m.uploadAccepted && senderIsActivePartner(msg)
        && it->mission_type == m.missionType && it->seq + 1 == m.totalCount;
}

// The stored mission flies unless the executor is off, an injected plan (guided, rescue,
// geofence return) other than the return an RTL item flies has taken over, or the mission it
// finished has been replaced; then the cursor is where the mission resumes.
static bool missionFlying(void)
{
    return flightPlanNavIsActive() && (!flightPlanNavIsInjectedPlanActive() || flightPlanNavIsMissionReturning())
        && (flightPlanNavGetState() != FP_NAV_COMPLETE || flightPlanNavIsMissionComplete());
}

static uint8_t missionCursor(void)
{
    if (missionFlying() && !flightPlanNavIsMissionReturning()) {
        return flightPlanNavGetCurrentIndex();
    }
    return flightPlanNavGetMissionIndex();
}

// Mission items vs stored waypoints. The stored waypoints carry their own
// speed; MAVLink carries it in MAV_CMD_DO_CHANGE_SPEED items, in effect for the
// positional waypoints that follow. So mission item seqs and waypoint indices
// differ, and every seq crossing between MAVLink and the executor goes through
// the numbering below.

// Modifier waypoints have no leg to fly, so no speed (YAW_RATE keeps its yaw
// rate there).
static bool waypointIsPositional(const waypoint_t *wp)
{
    switch (wp->type) {
    case WAYPOINT_TYPE_ALT_CHANGE:
    case WAYPOINT_TYPE_DELAY:
    case WAYPOINT_TYPE_YAW_RATE:
        return false;
    default:
        return true;
    }
}

// A YAW_RATE waypoint is no mission item: MAVLink has no command for a yaw
// rate limit (NAV_SET_YAW_SPEED's param2 is a vehicle speed). It stays in the
// stored plan, set by the CLI, and is left out of the MAVLink mission.
static bool waypointIsMissionItem(const waypoint_t *wp)
{
    return wp->type != WAYPOINT_TYPE_YAW_RATE;
}

// Index of the first waypoint from index on that is a mission item; the
// waypoint count when there is none.
static unsigned nextItemWaypoint(const flightPlanConfig_t *plan, unsigned index)
{
    while (index < plan->waypointCount && !waypointIsMissionItem(&plan->waypoints[index])) {
        index++;
    }
    return index;
}

// The numbering of the stored plan's items: the kept upload's, or else the
// canonical one, which leads each positional waypoint whose speed differs from
// the one in effect with a speed item. Fills in which seqs are speed items and
// returns the number of items.
static uint16_t missionNumbering(const flightPlanConfig_t *plan, uint8_t *speedItems)
{
    if (uploadNumberingApplies(storedPlanHash(plan))) {
        memcpy(speedItems, uploadNumbering.speedItems, MISSION_ITEM_BITS_BYTES);
        return uploadNumbering.count;
    }
    memset(speedItems, 0, MISSION_ITEM_BITS_BYTES);
    uint16_t seq = 0;
    uint16_t speedCmS = 0;
    for (unsigned i = 0; i < plan->waypointCount; i++) {
        const waypoint_t *wp = &plan->waypoints[i];
        if (!waypointIsMissionItem(wp)) {
            continue;
        }
        if (waypointIsPositional(wp) && wp->speed != speedCmS) {
            speedCmS = wp->speed;
            setSpeedItemBit(speedItems, seq++, true);
        }
        seq++;
    }
    return seq;
}

// Seq of the item for waypoint index, after any speed items leading it. A
// waypoint that is no mission item gives the item after it, and an index at or
// past the waypoint count gives the number of items.
static uint16_t missionItemSeq(const flightPlanConfig_t *plan, unsigned index)
{
    uint8_t speedItems[MISSION_ITEM_BITS_BYTES];
    const uint16_t count = missionNumbering(plan, speedItems);
    index = nextItemWaypoint(plan, index);
    unsigned stored = nextItemWaypoint(plan, 0);
    for (uint16_t seq = 0; seq < count; seq++) {
        if (!isSpeedItemBit(speedItems, seq)) {
            if (stored == index) {
                return seq;
            }
            stored = nextItemWaypoint(plan, stored + 1);
        }
    }
    return count;
}

static uint16_t missionItemCount(const flightPlanConfig_t *plan)
{
    return missionItemSeq(plan, plan->waypointCount);
}

// Waypoint index of item seq. A speed item gives the waypoint it leads, which
// is the waypoint count for a speed item at the end of an uploaded mission.
static bool missionItemAt(const flightPlanConfig_t *plan, uint16_t seq, uint8_t *index, bool *isSpeedItem)
{
    uint8_t speedItems[MISSION_ITEM_BITS_BYTES];
    if (seq >= missionNumbering(plan, speedItems)) {
        return false;
    }
    unsigned stored = nextItemWaypoint(plan, 0);
    for (uint16_t itemSeq = 0; itemSeq < seq; itemSeq++) {
        if (!isSpeedItemBit(speedItems, itemSeq)) {
            stored = nextItemWaypoint(plan, stored + 1);
        }
    }
    *index = (uint8_t)stored;
    *isSpeedItem = isSpeedItemBit(speedItems, seq);
    return true;
}

uint16_t mavMissionItemCount(void)
{
    return missionItemCount(flightPlanConfig());
}

// Where the executor starts for item seq (MISSION_START, SET_CURRENT): at the
// waypoint of the item, or at the YAW_RATE waypoints just before it, which have
// no item of their own and modify the leg it starts.
bool mavMissionItemToWaypointIndex(uint16_t seq, uint8_t *index)
{
    const flightPlanConfig_t *plan = flightPlanConfig();
    bool isSpeedItem;
    if (!missionItemAt(plan, seq, index, &isSpeedItem) || *index >= plan->waypointCount) {
        return false;
    }
    while (*index > 0 && !waypointIsMissionItem(&plan->waypoints[*index - 1])) {
        (*index)--;
    }
    return true;
}

// Keeps the numbering of the upload just stored, unless it is the canonical one.
static void keepUploadNumbering(const flightPlanConfig_t *plan, uint16_t count)
{
    uploadNumbering.planHash = 0;
    uint8_t canonical[MISSION_ITEM_BITS_BYTES];
    if (missionNumbering(plan, canonical) == count && memcmp(canonical, stagedSpeedItems, sizeof(canonical)) == 0) {
        return;
    }
    uploadNumbering.count = count;
    memcpy(uploadNumbering.speedItems, stagedSpeedItems, sizeof(uploadNumbering.speedItems));
    uploadNumbering.planHash = storedPlanHash(plan);
}

// The speed a speed item leading waypoint index gives: the speed of the first
// positional waypoint from there on. The one an upload's speed item gave may
// differ only where it had no effect (-1, or a speed overridden by the next
// speed item: those download as the speed that is flown; or one at the end,
// which downloads as the default).
static uint16_t speedItemSpeedCmS(const flightPlanConfig_t *plan, unsigned index)
{
    for (unsigned i = index; i < plan->waypointCount; i++) {
        if (waypointIsPositional(&plan->waypoints[i])) {
            return plan->waypoints[i].speed;
        }
    }
    return 0;
}

static void sendSpeedItem(uint8_t partnerSys, uint8_t partnerComp, uint16_t seq, uint16_t speedCmS)
{
    // -2 returns to the default speed: the autopilot max velocity.
    const float speedMps = speedCmS ? speedCmS * 0.01f : -2.0f;
    mavlink_msg_mission_item_int_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &txMsg,
        partnerSys, partnerComp, seq, MAV_FRAME_MISSION, MAV_CMD_DO_CHANGE_SPEED, 0, 1,
        SPEED_TYPE_GROUNDSPEED, speedMps, -1.0f, 0.0f,
        0, 0, 0.0f,
        MAV_MISSION_TYPE_MISSION);
    mavlinkSendMessage(&txMsg);
}

// MAV_CMD_NAV_WAYPOINT param3 for a FLYBY waypoint: any value above 0 means
// "pass by"; the arrival radius is the closest to what the executor flies.
static float flybyPassRadiusM(void)
{
    const uint16_t radiusCm = autopilotConfig()->waypointArrivalRadius;
    return radiusCm ? radiusCm * 0.01f : 1.0f;
}

static bool sendMissionItem(uint8_t partnerSys, uint8_t partnerComp, uint16_t seq)
{
    if (m.missionType == MAV_MISSION_TYPE_FENCE) {
        const fencePoint_t *fpt = &fenceStore.points[seq];
        mavlink_msg_mission_item_int_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &txMsg,
            partnerSys, partnerComp, seq, MAV_FRAME_GLOBAL, fpt->command, 0, 1,
            fpt->param1, 0.0f, 0.0f, 0.0f,
            fpt->lat, fpt->lon, 0.0f,
            MAV_MISSION_TYPE_FENCE);
        mavlinkSendMessage(&txMsg);
        return true;
    }

    const flightPlanConfig_t *plan = flightPlanConfig();
    uint8_t index;
    bool isSpeedItem;
    if (!missionItemAt(plan, seq, &index, &isSpeedItem)) {
        // The mission changed under the download
        return false;
    }
    if (isSpeedItem) {
        sendSpeedItem(partnerSys, partnerComp, seq, speedItemSpeedCmS(plan, index));
        return true;
    }
    const waypoint_t *wp = &plan->waypoints[index];

    uint16_t command;
    // MAV_FRAME_GLOBAL supersedes MAV_FRAME_GLOBAL_INT. An item without a
    // position or an altitude has no coordinate frame: MAV_FRAME_MISSION.
    uint8_t frame = MAV_FRAME_GLOBAL;
    float param1 = 0.0f;
    float param2 = 0.0f;
    float param3 = 0.0f;
    // A positional item's param4 is its yaw (or loiter exit track): NaN is the
    // vehicle's own, as the executor flies it; 0 would be north.
    float param4 = floatNan();
    int32_t lat = wp->latitude;
    int32_t lon = wp->longitude;
    float zM = wp->altitude * 0.01f;

    switch (wp->type) {
    case WAYPOINT_TYPE_HOLD:
        if (wp->pattern == WAYPOINT_PATTERN_ORBIT) {
            command = MAV_CMD_NAV_LOITER_TURNS;
            param1 = (float)wp->duration / (float)flightPlanNavOrbitPeriodDs(wp->speed);
#ifdef USE_WING
            param3 = autopilotWingLoiterRadiusM();
#else
            param3 = autopilotConfig()->waypointHoldRadius * 0.01f;
#endif
        } else {
            // FIGURE8 has no MAVLink vocabulary; it downloads as a plain
            // timed loiter (the pattern survives only in the stored mission).
            command = MAV_CMD_NAV_LOITER_TIME;
            param1 = wp->duration * 0.1f;
        }
        break;
    case WAYPOINT_TYPE_LAND:
        command = MAV_CMD_NAV_LAND;
        break;
    case WAYPOINT_TYPE_TAKEOFF:
        command = MAV_CMD_NAV_TAKEOFF;
        break;
    case WAYPOINT_TYPE_ALT_CHANGE:
        command = MAV_CMD_NAV_CONTINUE_AND_CHANGE_ALT;
        param1 = (float)wp->pattern;     // climb-mode round-trip
        param4 = 0.0f;
        lat = 0; lon = 0;                // no horizontal target
        break;
    case WAYPOINT_TYPE_DELAY:
        // Hour, minute and second -1: a delay in seconds, not a time of day.
        command = MAV_CMD_NAV_DELAY;
        frame = MAV_FRAME_MISSION;
        param1 = wp->duration * 0.1f;
        param2 = -1.0f;
        param3 = -1.0f;
        param4 = -1.0f;
        lat = 0; lon = 0; zM = 0.0f;
        break;
    case WAYPOINT_TYPE_FLYBY:
        // A pass radius (param3) above 0 passes by the waypoint; give the
        // radius it counts as reached at.
        command = MAV_CMD_NAV_WAYPOINT;
        param1 = wp->duration * 0.1f;
        param3 = flybyPassRadiusM();
        break;
    case WAYPOINT_TYPE_RTL:
        // All params are reserved. Their default is NaN, but not every ground station
        // and autopilot accepts that yet: 0, as in the reserved params of the other items.
        command = MAV_CMD_NAV_RETURN_TO_LAUNCH;
        frame = MAV_FRAME_MISSION;
        param4 = 0.0f;
        lat = 0; lon = 0; zM = 0.0f;
        break;
    case WAYPOINT_TYPE_FLYOVER:
    default:
        // Pass radius 0: pass through the waypoint.
        command = MAV_CMD_NAV_WAYPOINT;
        param1 = wp->duration * 0.1f;
        break;
    }

    // The item MISSION_CURRENT reports: at a CLI yaw rate, the item that it leads to.
    const uint8_t current = (seq == missionItemSeq(plan, missionCursor())) ? 1 : 0;

    mavlink_msg_mission_item_int_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &txMsg,
        partnerSys, partnerComp, seq, frame, command, current, 1,
        param1, param2, param3, param4,
        lat, lon, zM,
        MAV_MISSION_TYPE_MISSION);
    mavlinkSendMessage(&txMsg);
    return true;
}

// True for the fence item commands we accept and round-trip.
static bool isSupportedFenceCommand(uint16_t command)
{
    switch (command) {
    case MAV_CMD_NAV_FENCE_RETURN_POINT:
    case MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION:
    case MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION:
    case MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION:
    case MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION:
        return true;
    default:
        return false;
    }
}

static bool decodeFrameAltCm(uint8_t frame, float z, int32_t *altCmOut, uint8_t *resultOut)
{
    switch (mavlinkFrameAltToAmslCm(frame, z, altCmOut)) {
    case MAVLINK_FRAME_ALT_OK:
        return true;
    case MAVLINK_FRAME_ALT_INVALID:
        *resultOut = MAV_MISSION_INVALID_PARAM7;
        return false;
    case MAVLINK_FRAME_ALT_NO_HOME:
        *resultOut = MAV_MISSION_INVALID;
        return false;
    case MAVLINK_FRAME_ALT_UNSUPPORTED:
    default:
        *resultOut = MAV_MISSION_UNSUPPORTED_FRAME;
        return false;
    }
}

#define NAN_PARAM(n) (1U << ((n) - 1))

// The params 1 to 4 that MAVLink lets a command send as NaN, one bit each. These are the reserved
// params, whose default is NaN (older senders use 0), and the params where NaN keeps the system
// default: param4 (yaw or loiter exit track) and the approach altitude of a VTOL landing.
static uint8_t paramsThatMayBeNan(uint16_t command)
{
    switch (command) {
    case MAV_CMD_NAV_WAYPOINT:
    case MAV_CMD_NAV_LOITER_TURNS:
    case MAV_CMD_NAV_LOITER_TIME:
    case MAV_CMD_NAV_LAND_LOCAL:
        return NAN_PARAM(4);
    case MAV_CMD_NAV_LOITER_UNLIM:
        return NAN_PARAM(1) | NAN_PARAM(2) | NAN_PARAM(4);
    case MAV_CMD_NAV_LOITER_TO_ALT:
    case MAV_CMD_NAV_LAND:
        return NAN_PARAM(3) | NAN_PARAM(4);
    case MAV_CMD_NAV_VTOL_LAND:
    case MAV_CMD_NAV_SPLINE_WAYPOINT:
    case MAV_CMD_NAV_PAYLOAD_PLACE:
    case MAV_CMD_NAV_CONTINUE_AND_CHANGE_ALT:
        return NAN_PARAM(2) | NAN_PARAM(3) | NAN_PARAM(4);
    case MAV_CMD_NAV_TAKEOFF:
    case MAV_CMD_NAV_TAKEOFF_LOCAL:
        return NAN_PARAM(2) | NAN_PARAM(4);
    case MAV_CMD_NAV_VTOL_TAKEOFF:
        return NAN_PARAM(1) | NAN_PARAM(3) | NAN_PARAM(4);
    case MAV_CMD_NAV_RETURN_TO_LAUNCH:
        return NAN_PARAM(1) | NAN_PARAM(2) | NAN_PARAM(3) | NAN_PARAM(4);
    default:
        return 0;
    }
}

static bool paramsAreValid(const mavlink_mission_item_int_t *it)
{
    const float params[] = { it->param1, it->param2, it->param3, it->param4 };
    const uint8_t mayBeNan = paramsThatMayBeNan(it->command);
    for (unsigned i = 0; i < ARRAYLEN(params); i++) {
        if (!floatIsFinite(params[i]) && !((mayBeNan & (1U << i)) && floatIsNan(params[i]))) {
            return false;
        }
    }
    return true;
}

// MAV_CMD_DO_CHANGE_SPEED in an upload sets the speed of the positional
// waypoints that follow: a speed, -1 to keep the speed in effect, or -2 for the
// default (the autopilot max velocity). It is decoded as the command is.
static bool decodeChangeSpeed(const mavlink_mission_item_int_t *it, uint16_t *speedCmS, uint8_t *resultOut)
{
    switch (mavlinkDecodeChangeSpeed(it->param1, it->param2, it->param3, speedCmS)) {
    case MAVLINK_SPEED_SET:
    case MAVLINK_SPEED_NO_CHANGE:
        return true;
    case MAVLINK_SPEED_DEFAULT:
        *speedCmS = 0;
        return true;
    case MAVLINK_SPEED_INVALID_TYPE:
        *resultOut = MAV_MISSION_INVALID_PARAM1;
        return false;
    case MAVLINK_SPEED_INVALID_THROTTLE:
        *resultOut = MAV_MISSION_INVALID_PARAM3;
        return false;
    case MAVLINK_SPEED_INVALID_SPEED:
    default:
        *resultOut = MAV_MISSION_INVALID_PARAM2;
        return false;
    }
}

static bool mapMavCmdToWaypoint(const mavlink_mission_item_int_t *it, uint16_t speedCmS, waypoint_t *wp,
                                uint8_t *resultOut)
{
    if (it->command == MAV_CMD_NAV_SET_YAW_SPEED) {
        // A turn angle at a vehicle speed. The CLI's YAW_RATE, a yaw rate
        // limit, is not that, and the executor has nothing else to map it to.
        *resultOut = MAV_MISSION_UNSUPPORTED;
        return false;
    }

    // Modifier commands and RTL carry no horizontal position; the generic lat/lon range
    // check and frame-based alt decode are skipped (with ALT_CHANGE pulling alt
    // explicitly below). DELAY and RTL ignore all coord fields.
    const bool isModifier = (it->command == MAV_CMD_NAV_CONTINUE_AND_CHANGE_ALT)
                         || (it->command == MAV_CMD_NAV_DELAY);
    const bool noPosition = isModifier || (it->command == MAV_CMD_NAV_RETURN_TO_LAUNCH);

    int32_t altCm = 0;
    if (!noPosition) {
        if (!decodeFrameAltCm(it->frame, it->z, &altCm, resultOut)) {
            return false;
        }
        if (it->x < -900000000 || it->x > 900000000) {
            *resultOut = MAV_MISSION_INVALID_PARAM5_X;
            return false;
        }
        if (it->y < -1800000000 || it->y > 1800000000) {
            *resultOut = MAV_MISSION_INVALID_PARAM6_Y;
            return false;
        }
    }
    if (!paramsAreValid(it)) {
        *resultOut = MAV_MISSION_INVALID;
        return false;
    }

    wp->latitude = noPosition ? 0 : it->x;
    wp->longitude = noPosition ? 0 : it->y;
    wp->altitude = altCm;
    wp->speed = isModifier ? 0 : speedCmS;
    wp->duration = 0;
    wp->pattern = WAYPOINT_PATTERN_NONE;
    // MAVLink has no vocabulary for a per-waypoint climb rate or nose behaviour, so an uploaded
    // mission flies them at their defaults (as FIGURE8 does with its pattern).
    wp->vertRate = 0;
    wp->yawBehaviour = WAYPOINT_YAW_DEFAULT;

    switch (it->command) {
    case MAV_CMD_NAV_WAYPOINT:
    case MAV_CMD_NAV_SPLINE_WAYPOINT:
        // NAV_WAYPOINT param3 is the pass radius: 0 passes through the
        // waypoint (FLYOVER), anything else passes by it (FLYBY; the sign
        // only gives the orbit direction). The radius itself is not stored:
        // the executor flies its own corner.
        // SPLINE_WAYPOINT shares the param1/x/y/z layout with NAV_WAYPOINT; the
        // executor flies a straight line through it, which is a faithful
        // approximation for the QGC plan-editor's curved preview.
        wp->type = (it->command == MAV_CMD_NAV_SPLINE_WAYPOINT || it->param3 != 0.0f)
            ? WAYPOINT_TYPE_FLYBY : WAYPOINT_TYPE_FLYOVER;
        if (it->param1 > 0.0f) {
            const float ds = it->param1 * 10.0f;
            wp->duration = (ds >= UINT16_MAX) ? UINT16_MAX : (uint16_t)ds;
        }
        break;
    case MAV_CMD_NAV_LOITER_TIME:
        wp->type = WAYPOINT_TYPE_HOLD;
        if (it->param1 > 0.0f) {
            const float ds = it->param1 * 10.0f;
            wp->duration = (ds >= UINT16_MAX) ? UINT16_MAX : (uint16_t)ds;
        }
        break;
    case MAV_CMD_NAV_LOITER_TURNS: {
        // param1 = turns, converted to a hold duration at the executor's
        // orbit rate. param3's radius is ignored: the orbit flies at the
        // configured ap_waypoint_hold_radius.
        wp->type = WAYPOINT_TYPE_HOLD;
        wp->pattern = WAYPOINT_PATTERN_ORBIT;
        if (it->param1 > 0.0f) {
            const float ds = it->param1 * (float)flightPlanNavOrbitPeriodDs(wp->speed);
            // Rounded: the turns of a download can multiply back to just below the stored duration.
            wp->duration = (ds >= UINT16_MAX) ? UINT16_MAX : (uint16_t)lrintf(ds);
        }
        break;
    }
    case MAV_CMD_NAV_LOITER_UNLIM:
        wp->type = WAYPOINT_TYPE_HOLD;
        wp->duration = UINT16_MAX;
        break;
    case MAV_CMD_NAV_LOITER_TO_ALT:
        // Best-effort: hold at lat/lon. The "loiter until alt reached" latch
        // needs executor work — without it the waypoint advances on arrival
        // like any other HOLD-zero. Capability follow-up.
        wp->type = WAYPOINT_TYPE_HOLD;
        break;
    case MAV_CMD_NAV_LAND:
    case MAV_CMD_NAV_VTOL_LAND:
    case MAV_CMD_NAV_LAND_LOCAL:
        // VTOL_LAND is the multi-rotor-half of a quadplane landing; on a pure
        // multirotor it has the same semantics as NAV_LAND. LAND_LOCAL is the
        // local-frame variant — the frame check rejects actual LOCAL_NED items
        // before we get here; the case is kept for protocol completeness in
        // case a GCS sends LAND_LOCAL with a global frame.
        wp->type = WAYPOINT_TYPE_LAND;
        break;
    case MAV_CMD_NAV_PAYLOAD_PLACE:
        // Treated as LAND for now — descend to the named position. The actual
        // payload-release step is a capability follow-up (no release mechanism
        // on a Betaflight quad today).
        wp->type = WAYPOINT_TYPE_LAND;
        break;
    case MAV_CMD_NAV_TAKEOFF:
    case MAV_CMD_NAV_VTOL_TAKEOFF:
    case MAV_CMD_NAV_TAKEOFF_LOCAL:
        // VTOL_TAKEOFF likewise collapses to NAV_TAKEOFF on a multirotor; the
        // "transition heading" param is fixed-wing-only and ignored.
        // TAKEOFF_LOCAL is the local-frame variant — see LAND_LOCAL note.
        wp->type = WAYPOINT_TYPE_TAKEOFF;
        break;
    case MAV_CMD_NAV_CONTINUE_AND_CHANGE_ALT: {
        // Modifier: re-targets the next positional waypoint's altitude. param1
        // is the climb-mode (0=Neutral, 1=Climbing, 2=Descending) — preserved
        // for round-trip but not yet enforced by the executor.
        if (it->param1 < -0.5f || it->param1 > 2.5f) {
            *resultOut = MAV_MISSION_INVALID_PARAM1;
            return false;
        }
        int32_t modAltCm;
        if (!decodeFrameAltCm(it->frame, it->z, &modAltCm, resultOut)) {
            return false;
        }
        wp->type = WAYPOINT_TYPE_ALT_CHANGE;
        wp->altitude = modAltCm;
        wp->pattern = (uint8_t)lrintf(it->param1);
        break;
    }
    case MAV_CMD_NAV_DELAY: {
        // Modifier: scales cruise on the next leg so traversal ≈ delay seconds.
        // ToD form (param1 == -1 with HH:MM:SS) is rejected — Betaflight targets
        // don't universally have RTC.
        if (it->param1 < 0.0f) {
            *resultOut = MAV_MISSION_INVALID_PARAM1;
            return false;
        }
        const float ds = it->param1 * 10.0f;
        wp->type = WAYPOINT_TYPE_DELAY;
        wp->duration = (ds >= UINT16_MAX) ? UINT16_MAX : (uint16_t)ds;
        break;
    }
    case MAV_CMD_NAV_RETURN_TO_LAUNCH:
        // Keeps the speed in effect, so that a download needs no extra speed
        // item; the return itself flies at RTL mode's speed.
        wp->type = WAYPOINT_TYPE_RTL;
        break;
    // Still rejected — no positional or modifier mapping that's safe to fit:
    //   NAV_ROI               — camera target; mapping to HOLD would fly the
    //                           vehicle to the camera point
    //   NAV_PATHPLANNING      — planner enable/disable, not a goal
    //   NAV_GUIDED_ENABLE     — off-board control toggle
    //   NAV_FENCE_* / NAV_RALLY_POINT — different mission_type, rejected
    //                           earlier by the MISSION_TYPE_MISSION filter
    default:
        *resultOut = MAV_MISSION_UNSUPPORTED;
        return false;
    }
    return true;
}

// Writing flash stalls the loop, so a mission changed in flight is saved after disarm.
static void missionStoreChanged(void)
{
    flightPlanNavMissionChanged();
    if (ARMING_FLAG(ARMED)) {
        missionSavePending = true;
    } else {
        missionSavePending = false;
        saveConfigAndNotify();
    }
}

static void handleRequestList(const mavlink_message_t *msg, uint8_t missionType)
{
    const uint16_t count = (missionType == MAV_MISSION_TYPE_FENCE)
        ? fenceStore.count
        : missionItemCount(flightPlanConfig());
    m.partnerSys = msg->sysid;
    m.partnerComp = msg->compid;
    m.missionType = missionType;
    m.uploadAccepted = false;

    if (count == 0) {
        sendCount(msg->sysid, msg->compid, missionType, 0);
        m.state = MISSION_IDLE;
        return;
    }

    m.state = MISSION_SENDING;
    m.nextSeq = 0;
    m.totalCount = count;
    m.planId = planIdOf(missionType);
    m.lastActivityMs = millis();
    sendCount(msg->sysid, msg->compid, missionType, count);
}

static void handleRequestInt(const mavlink_message_t *msg)
{
    mavlink_mission_request_int_t req;
    mavlink_msg_mission_request_int_decode(msg, &req);

    if (!targetIsUs(req.target_system, req.target_component)) {
        return;
    }
    if (m.state != MISSION_SENDING || !senderIsActivePartner(msg)) {
        return;
    }
    if (req.mission_type != m.missionType) {
        sendAck(msg->sysid, msg->compid, req.mission_type, MAV_MISSION_UNSUPPORTED);
        m.state = MISSION_IDLE;
        return;
    }
    // Allow current seq or one-back retransmit; everything else is out of sequence.
    if (req.seq != m.nextSeq && !(m.nextSeq > 0 && req.seq == m.nextSeq - 1)) {
        sendAck(msg->sysid, msg->compid, m.missionType, MAV_MISSION_INVALID_SEQUENCE);
        m.state = MISSION_IDLE;
        return;
    }
    if (req.seq >= m.totalCount) {
        sendAck(msg->sysid, msg->compid, m.missionType, MAV_MISSION_INVALID_SEQUENCE);
        m.state = MISSION_IDLE;
        return;
    }

    // An edit (by CLI) part way through a download would mix two plans under the first one's id,
    // so the download is cancelled; the GCS starts a new one for the new plan.
    if (planIdOf(m.missionType) != m.planId || !sendMissionItem(msg->sysid, msg->compid, req.seq)) {
        sendAck(msg->sysid, msg->compid, m.missionType, MAV_MISSION_OPERATION_CANCELLED);
        m.state = MISSION_IDLE;
        return;
    }
    if (req.seq == m.totalCount - 1) {
        // Final item — partner is expected to send MISSION_ACK; drop to IDLE on receipt
        // or via the SENDING-idle timeout.
        m.nextSeq = req.seq + 1;
    } else if (req.seq == m.nextSeq) {
        m.nextSeq++;
    }
    m.lastActivityMs = millis();
}

// The executor reads the waypoint table while it flies a mission, and a
// pending mission ground start keeps a waypoint index into it. Do not change
// the mission store in either state.
static bool missionStoreLocked(void)
{
    return flightPlanNavIsFlyingMission() || mavlinkMissionStartPending();
}

static void handleCount(const mavlink_message_t *msg)
{
    mavlink_mission_count_t mc;
    mavlink_msg_mission_count_decode(msg, &mc);

    if (!targetIsUs(mc.target_system, mc.target_component)) {
        return;
    }

    if (mc.mission_type == MAV_MISSION_TYPE_FENCE) {
        if (mc.count > MAX_FENCE_POINTS) {
            sendAck(msg->sysid, msg->compid, MAV_MISSION_TYPE_FENCE, MAV_MISSION_NO_SPACE);
            return;
        }
        m.uploadAccepted = false;
        // MAVLink semantics: MISSION_COUNT begins a full replacement, so drop
        // the old fence up front (as the waypoint path does) rather than leave a
        // half-overwritten store visible mid-transfer. A partner that aborts must
        // re-upload; the fence is RAM-only and not yet enforced, so no armed
        // behaviour depends on it surviving a failed transfer.
        fenceStore.count = 0;
        if (mc.count == 0) {
            sendAck(msg->sysid, msg->compid, MAV_MISSION_TYPE_FENCE, MAV_MISSION_ACCEPTED);
            m.state = MISSION_IDLE;
            return;
        }
        m.state = MISSION_RECEIVING;
        m.missionType = MAV_MISSION_TYPE_FENCE;
        m.nextSeq = 0;
        m.totalCount = mc.count;
        m.partnerSys = msg->sysid;
        m.partnerComp = msg->compid;
        m.lastActivityMs = millis();
        m.retries = 0;
        sendRequestInt(msg->sysid, msg->compid, MAV_MISSION_TYPE_FENCE, 0);
        return;
    }

    if (mc.mission_type != MAV_MISSION_TYPE_MISSION) {
        sendAck(msg->sysid, msg->compid, mc.mission_type, MAV_MISSION_UNSUPPORTED);
        return;
    }
    if (missionStoreLocked()) {
        sendAck(msg->sysid, msg->compid, MAV_MISSION_TYPE_MISSION, MAV_MISSION_DENIED);
        return;
    }
    // The count is of mission items, DO_CHANGE_SPEED items included; the
    // waypoints the items store are checked against MAX_WAYPOINTS as they come.
    if (mc.count > MAX_MISSION_ITEMS) {
        sendAck(msg->sysid, msg->compid, MAV_MISSION_TYPE_MISSION, MAV_MISSION_NO_SPACE);
        return;
    }
    m.uploadAccepted = false;
    if (mc.count == 0) {
        flightPlanConfigMutable()->waypointCount = 0;
        uploadNumbering.planHash = 0;
        missionStoreChanged();
        sendAck(msg->sysid, msg->compid, MAV_MISSION_TYPE_MISSION, MAV_MISSION_ACCEPTED);
        m.state = MISSION_IDLE;
        return;
    }

    // Items go to stagedWaypoints. The active mission stays unchanged
    // until the upload is complete and accepted.
    m.state = MISSION_RECEIVING;
    m.missionType = MAV_MISSION_TYPE_MISSION;
    m.nextSeq = 0;
    m.totalCount = mc.count;
    m.stagedCount = 0;
    m.stagedSpeedCmS = 0;
    memset(stagedSpeedItems, 0, sizeof(stagedSpeedItems));
    m.partnerSys = msg->sysid;
    m.partnerComp = msg->compid;
    m.lastActivityMs = millis();
    m.retries = 0;
    sendRequestInt(msg->sysid, msg->compid, MAV_MISSION_TYPE_MISSION, 0);
}

// Stage one item of a mission upload. A speed item is not stored: it sets the
// speed of the waypoints that follow.
static bool stageMissionItem(const mavlink_mission_item_int_t *it, uint8_t *resultOut)
{
    if (it->command == MAV_CMD_DO_CHANGE_SPEED) {
        if (!decodeChangeSpeed(it, &m.stagedSpeedCmS, resultOut)) {
            return false;
        }
    } else {
        waypoint_t wp;
        if (!mapMavCmdToWaypoint(it, m.stagedSpeedCmS, &wp, resultOut)) {
            return false;
        }
        if (m.stagedCount >= MAX_WAYPOINTS) {
            *resultOut = MAV_MISSION_NO_SPACE;
            return false;
        }
        stagedWaypoints[m.stagedCount++] = wp;
    }
    setSpeedItemBit(stagedSpeedItems, it->seq, it->command == MAV_CMD_DO_CHANGE_SPEED);
    return true;
}

// The last item of a mission upload is in: replace the stored mission with the staged one.
static void storeStagedMission(void)
{
    // Speed items alone are no mission: stored, they would leave no waypoints,
    // and so neither the items nor a plan id to download. A mission is cleared
    // with a count of 0 or MISSION_CLEAR_ALL.
    if (m.stagedCount == 0) {
        abortUpload(MAV_MISSION_INVALID);
        return;
    }

    if (missionStoreLocked()) {
        abortUpload(MAV_MISSION_DENIED);
        return;
    }

    flightPlanConfig_t *plan = flightPlanConfigMutable();
    memcpy(plan->waypoints, stagedWaypoints, m.stagedCount * sizeof(stagedWaypoints[0]));
    plan->waypointCount = m.stagedCount;
    keepUploadNumbering(plan, m.totalCount);
    missionStoreChanged();
    acceptUpload();
}

static void handleItemInt(const mavlink_message_t *msg)
{
    mavlink_mission_item_int_t it;
    mavlink_msg_mission_item_int_decode(msg, &it);

    if (!targetIsUs(it.target_system, it.target_component)) {
        return;
    }
    if (isRepeatOfAcceptedLastItem(msg, &it)) {
        sendUploadAccepted(m.partnerSys, m.partnerComp, m.missionType);
        return;
    }
    if (m.state != MISSION_RECEIVING || !senderIsActivePartner(msg)) {
        return;
    }
    if (it.mission_type != m.missionType) {
        abortUpload(MAV_MISSION_UNSUPPORTED);
        return;
    }
    if (it.seq != m.nextSeq) {
        abortUpload(MAV_MISSION_INVALID_SEQUENCE);
        return;
    }

    if (m.missionType == MAV_MISSION_TYPE_FENCE) {
        if (!isSupportedFenceCommand(it.command)) {
            abortUpload(MAV_MISSION_UNSUPPORTED);
            return;
        }
        fenceStore.points[it.seq].command = it.command;
        fenceStore.points[it.seq].lat = it.x;
        fenceStore.points[it.seq].lon = it.y;
        fenceStore.points[it.seq].param1 = it.param1;

        m.nextSeq++;
        m.lastActivityMs = millis();
        m.retries = 0;

        if (m.nextSeq < m.totalCount) {
            sendRequestInt(msg->sysid, msg->compid, MAV_MISSION_TYPE_FENCE, m.nextSeq);
            return;
        }
        fenceStore.count = (uint8_t)m.totalCount;
        acceptUpload();
        return;
    }

    uint8_t result = MAV_MISSION_ACCEPTED;
    if (!stageMissionItem(&it, &result)) {
        abortUpload(result);
        return;
    }

    m.nextSeq++;
    m.lastActivityMs = millis();
    m.retries = 0;

    if (m.nextSeq < m.totalCount) {
        sendRequestInt(msg->sysid, msg->compid, MAV_MISSION_TYPE_MISSION, m.nextSeq);
        return;
    }
    storeStagedMission();
}

static void handleClearAll(const mavlink_message_t *msg)
{
    mavlink_mission_clear_all_t mc;
    mavlink_msg_mission_clear_all_decode(msg, &mc);
    if (!targetIsUs(mc.target_system, mc.target_component)) {
        return;
    }

    // mission_type 255 (MAV_MISSION_TYPE_ALL) clears every store.
    const bool clearMission = (mc.mission_type == MAV_MISSION_TYPE_MISSION || mc.mission_type == MAV_MISSION_TYPE_ALL);
    const bool clearFence = (mc.mission_type == MAV_MISSION_TYPE_FENCE || mc.mission_type == MAV_MISSION_TYPE_ALL);

    if (!clearMission && !clearFence) {
        sendAck(msg->sysid, msg->compid, mc.mission_type, MAV_MISSION_UNSUPPORTED);
        return;
    }
    if (clearMission && missionStoreLocked()) {
        sendAck(msg->sysid, msg->compid, mc.mission_type, MAV_MISSION_DENIED);
        return;
    }

    if (clearFence) {
        fenceStore.count = 0;
    }
    if (clearMission) {
        flightPlanConfigMutable()->waypointCount = 0;
        uploadNumbering.planHash = 0;
        missionStoreChanged();
    }
    sendAck(msg->sysid, msg->compid, mc.mission_type, MAV_MISSION_ACCEPTED);
    m.state = MISSION_IDLE;
    m.uploadAccepted = false;
}

static void handleMissionAck(const mavlink_message_t *msg)
{
    mavlink_mission_ack_t ack;
    mavlink_msg_mission_ack_decode(msg, &ack);
    if (!targetIsUs(ack.target_system, ack.target_component)) {
        return;
    }
    if (m.state == MISSION_SENDING && senderIsActivePartner(msg)) {
        m.state = MISSION_IDLE;
    }
}

static void onWaypointReached(uint8_t index)
{
    m.pendingReachedSeq = missionItemSeq(flightPlanConfig(), index);
}

// Pack and send MISSION_CURRENT from live executor state. Sent at 1 Hz from the
// telemetry stream table and once immediately when a ground station sets the current item.
void mavMissionSendCurrent(void)
{
    const flightPlanConfig_t *plan = flightPlanConfig();
    const uint16_t total = missionItemCount(plan);
    const bool flying = missionFlying();
    const uint16_t seq = total ? missionItemSeq(plan, missionCursor()) : 0;
    const uint8_t missionMode = flying ? 1 : 2;
    uint8_t missionState;
    if (total == 0) {
        missionState = MISSION_STATE_NO_MISSION;
    } else if (flying) {
        missionState = (flightPlanNavGetState() == FP_NAV_COMPLETE) ? MISSION_STATE_COMPLETE : MISSION_STATE_ACTIVE;
    } else if (flightPlanNavIsMissionPaused()) {
        missionState = MISSION_STATE_PAUSED;
    } else {
        missionState = MISSION_STATE_NOT_STARTED;
    }
    // A total of 0 means "not supported"; no mission is UINT16_MAX.
    mavlink_msg_mission_current_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &txMsg,
        seq, total ? total : UINT16_MAX, missionState, missionMode, missionPlanId(), 0, 0);
    mavlinkSendMessage(&txMsg);
}

uint8_t mavMissionSetCurrent(int32_t seq, bool reset)
{
    const flightPlanConfig_t *plan = flightPlanConfig();
    const uint16_t total = missionItemCount(plan);
    if (total == 0 || seq >= total) {
        return MAV_RESULT_FAILED;
    }
    // There are no jump counters, so a reset only has a completed mission to act on.
    const bool restart = reset && flightPlanNavIsMissionComplete();
    if (seq >= 0 || restart) {
        const uint16_t item = (seq >= 0) ? seq : missionItemSeq(plan, missionCursor());
        uint8_t index;
        if (!mavMissionItemToWaypointIndex(item, &index)) {
            return MAV_RESULT_FAILED;
        }
        // A reset flies the leg to the current item again, with the modifiers in front of it.
        while (seq < 0 && index > 0 && !waypointIsPositional(&plan->waypoints[index - 1])) {
            index--;
        }
        // A ground start that waits for a position flies from the item it was given.
        if (mavlinkMissionStartPending() || !flightPlanNavSetCurrentIndex(index)) {
            return MAV_RESULT_TEMPORARILY_REJECTED;
        }
    }
    mavMissionSendCurrent();
    return MAV_RESULT_ACCEPTED;
}

static void handleSetCurrent(const mavlink_message_t *msg)
{
    mavlink_mission_set_current_t sc;
    mavlink_msg_mission_set_current_decode(msg, &sc);
    if (!targetIsUs(sc.target_system, sc.target_component)) {
        return;
    }
    // MISSION_CURRENT is the reply to a success.
    if (mavMissionSetCurrent(sc.seq, false) != MAV_RESULT_ACCEPTED) {
        // Per spec, a failed SET_CURRENT is reported via MISSION_ACK(MAV_MISSION_ERROR).
        sendAck(msg->sysid, msg->compid, MAV_MISSION_TYPE_MISSION, MAV_MISSION_ERROR);
    }
}

// Runs each time the telemetry link comes up. It ends a transfer; the kept
// upload numbering belongs to the stored plan, so it stays.
void mavMissionInit(void)
{
    memset(&m, 0, sizeof(m));
    m.state = MISSION_IDLE;
    m.pendingReachedSeq = -1;
    flightPlanNavSetReachedListener(onWaypointReached);
}

bool mavMissionHandleMessage(const mavlink_message_t *msg)
{
    // Each handler decodes the typed payload and applies its own target filter
    // via targetIsUs(); per-message session-partner enforcement also lives in
    // the handlers that act on an active transfer.
    switch (msg->msgid) {
    case MAVLINK_MSG_ID_MISSION_REQUEST_LIST: {
        mavlink_mission_request_list_t r;
        mavlink_msg_mission_request_list_decode(msg, &r);
        if (!targetIsUs(r.target_system, r.target_component)) {
            return true;
        }
        if (r.mission_type != MAV_MISSION_TYPE_MISSION && r.mission_type != MAV_MISSION_TYPE_FENCE) {
            sendAck(msg->sysid, msg->compid, r.mission_type, MAV_MISSION_UNSUPPORTED);
            return true;
        }
        handleRequestList(msg, r.mission_type);
        return true;
    }
    case MAVLINK_MSG_ID_MISSION_REQUEST_INT:
        handleRequestInt(msg);
        return true;
    case MAVLINK_MSG_ID_MISSION_COUNT:
        handleCount(msg);
        return true;
    case MAVLINK_MSG_ID_MISSION_ITEM_INT:
        handleItemInt(msg);
        return true;
    case MAVLINK_MSG_ID_MISSION_SET_CURRENT:
        handleSetCurrent(msg);
        return true;
    case MAVLINK_MSG_ID_MISSION_CLEAR_ALL:
        handleClearAll(msg);
        return true;
    case MAVLINK_MSG_ID_MISSION_ACK:
        handleMissionAck(msg);
        return true;
    default:
        return false;
    }
}

void mavMissionSaveIfDisarmed(void)
{
    if (missionSavePending && !ARMING_FLAG(ARMED)) {
        missionSavePending = false;
        saveConfigAndNotify();
    }
}

void mavMissionUpdate(timeMs_t nowMs)
{
    // RECEIVING timeout: retransmit REQUEST_INT, give up after MAX_RETRY.
    if (m.state == MISSION_RECEIVING && (nowMs - m.lastActivityMs) >= MISSION_UPLOAD_RETRY_MS) {
        if (m.retries >= MISSION_UPLOAD_MAX_RETRY) {
            abortUpload(MAV_MISSION_OPERATION_CANCELLED);
        } else {
            m.retries++;
            m.lastActivityMs = nowMs;
            sendRequestInt(m.partnerSys, m.partnerComp, m.missionType, m.nextSeq);
        }
    }

    // SENDING idle: spec leaves recovery to the partner; just drop state.
    if (m.state == MISSION_SENDING && (nowMs - m.lastActivityMs) >= MISSION_DOWNLOAD_IDLE_MS) {
        m.state = MISSION_IDLE;
    }

    // MISSION_ITEM_REACHED — drain as soon as the executor flagged one.
    if (m.pendingReachedSeq >= 0) {
        mavlink_msg_mission_item_reached_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &txMsg,
            (uint16_t)m.pendingReachedSeq);
        mavlinkSendMessage(&txMsg);
        m.pendingReachedSeq = -1;
    }
}

#endif // ENABLE_TELEMETRY_MAVLINK_MISSION
