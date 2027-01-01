/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

/*
 * telemetry_mavlink.c
 *
 * Author: Konstantin Sharlaimov
 */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#if defined(USE_TELEMETRY_MAVLINK)

#include "common/maths.h"
#include "common/axis.h"
#include "common/color.h"
#include "common/time.h"
#include "common/utils.h"

#include "config/feature.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "pg/autopilot.h"
#include "pg/mavlink_gcs.h"
#include "pg/rx.h"

#include "drivers/accgyro/accgyro.h"
#include "drivers/motor.h"
#include "drivers/sensor.h"
#include "drivers/system.h"
#include "drivers/time.h"

#include "config/config.h"
#include "fc/core.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "flight/autopilot.h"
#include "flight/flight_plan_nav.h"
#include "flight/mixer.h"
#include "flight/pid.h"
#include "flight/pos_hold.h"
#include "flight/imu.h"
#include "flight/failsafe.h"
#include "flight/position.h"
#include "flight/position_estimator.h"

#include "io/serial.h"
#include "io/serial_feature_map.h"
#include "io/gimbal.h"
#include "io/gps.h"
#include "io/ledstrip.h"

#include "rx/rx.h"
#include "rx/mavlink.h"

#include "scheduler/scheduler.h"

#include "sensors/sensors.h"
#include "sensors/acceleration.h"
#include "sensors/gyro.h"
#include "sensors/barometer.h"
#include "sensors/boardalignment.h"
#include "sensors/battery.h"
#include "sensors/compass.h"

#include "telemetry/telemetry.h"

// Included before telemetry/mavlink.h so its forward-typedef of mavlink_message_t
// yields to the real (identical) one rather than clashing.
#include "telemetry/mavlink_lib.h"

#include "telemetry/mavlink.h"
#include "telemetry/mavlink_frame.h"
#if ENABLE_TELEMETRY_MAVLINK_MISSION
#include "telemetry/mavlink_mission.h"
#endif
#if ENABLE_TELEMETRY_MAVLINK_PARAM
#include "telemetry/mavlink_param.h"
#endif

#include "build/debug.h"
#include "build/version.h"

#define TELEMETRY_MAVLINK_INITIAL_PORT_MODE MODE_RXTX
#define TELEMETRY_MAVLINK_MAXRATE 50
#define TELEMETRY_MAVLINK_DELAY ((1000 * 1000) / TELEMETRY_MAVLINK_MAXRATE)

#define MAVLINK_COMPONENT_ID MAV_COMP_ID_AUTOPILOT1
extern uint16_t rssi; // FIXME dependency on mw.c

static serialPort_t *mavlinkPort = NULL;
static serialPortIdentifier_e telemetryPort = SERIAL_PORT_NONE;

static bool mavlinkTelemetryEnabled =  false;
static portSharing_e mavlinkPortSharing;
static uint32_t lastMavlinkMessageTime = 0;
static armingDisableFlags_e lastArmingDisableFlags = 0;

static mavlink_message_t mavRxMsg;
static mavlink_status_t mavRxStatus;
static volatile bool mavlinkPortOwned = false;

#define MAVLINK_RADIO_STATUS_TIMEOUT_MS 5000
static volatile uint8_t radioTxbufFree;
static volatile timeMs_t radioStatusMs;
static volatile uint8_t radioStatusSeq;
static uint8_t radioStatusSeenSeq;
static bool radioStatusFresh;

#define MAVLINK_GCS_TIMEOUT_MS 3000
static uint32_t gcsSysid;
static timeMs_t gcsLastSeenMs;

// Betaflight-specific MAVLink custom_mode values. Stable enumeration emitted in
// HEARTBEAT.custom_mode and advertised via AVAILABLE_MODES; consumed in T3 by
// MAV_CMD_DO_SET_MODE handling.
typedef enum {
    BF_MAV_MODE_ACRO = 0,
    BF_MAV_MODE_ANGLE,
    BF_MAV_MODE_HORIZON,
    BF_MAV_MODE_ALT_HOLD,
    BF_MAV_MODE_POS_HOLD,
    BF_MAV_MODE_AUTOPILOT,
    BF_MAV_MODE_RTL,
    BF_MAV_MODE_FAILSAFE,
    BF_MAV_MODE_GUIDED,
    BF_MAV_MODE_TAKEOFF,
    BF_MAV_MODE_LAND,
    BF_MAV_MODE_HOLD,
    BF_MAV_MODE_COUNT,
} bfMavMode_e;

typedef struct {
    const char *name;
    uint8_t standardMode;
    uint32_t properties;
} bfMavModeDescriptor_t;

#if ENABLE_TELEMETRY_MAVLINK_COMMANDS && ENABLE_FLIGHT_PLAN && ENABLE_REMOTE_ARM && defined(USE_POSITION_HOLD) && !defined(USE_WING)
#define MAVLINK_GROUND_START 1
#else
#define MAVLINK_GROUND_START 0
#endif

// The mode set is fixed at build time, so its sequence number never changes
#define BF_MAV_MODES_SEQ 2

#if ENABLE_FLIGHT_PLAN
#define BF_MAV_GUIDED_PROPERTIES 0
#else
#define BF_MAV_GUIDED_PROPERTIES MAV_MODE_PROPERTY_NOT_USER_SELECTABLE
#endif
#if ENABLE_FLIGHT_PLAN && !defined(USE_WING)
#define BF_MAV_LAND_PROPERTIES 0
#else
#define BF_MAV_LAND_PROPERTIES MAV_MODE_PROPERTY_NOT_USER_SELECTABLE
#endif

static const bfMavModeDescriptor_t bfMavModeDescriptors[BF_MAV_MODE_COUNT] = {
    [BF_MAV_MODE_ACRO]      = { "Acro",      MAV_STANDARD_MODE_NON_STANDARD,  0 },
    [BF_MAV_MODE_ANGLE]     = { "Angle",     MAV_STANDARD_MODE_NON_STANDARD,  0 },
    [BF_MAV_MODE_HORIZON]   = { "Horizon",   MAV_STANDARD_MODE_NON_STANDARD,  0 },
    [BF_MAV_MODE_ALT_HOLD]  = { "Alt Hold",  MAV_STANDARD_MODE_ALTITUDE_HOLD, 0 },
    [BF_MAV_MODE_POS_HOLD]  = { "Pos Hold",  MAV_STANDARD_MODE_POSITION_HOLD, 0 },
    [BF_MAV_MODE_AUTOPILOT] = { "Autopilot", MAV_STANDARD_MODE_MISSION,       0 },
    [BF_MAV_MODE_RTL]       = { "RTL",       MAV_STANDARD_MODE_SAFE_RECOVERY, 0 },
    [BF_MAV_MODE_FAILSAFE]  = { "Failsafe",  MAV_STANDARD_MODE_SAFE_RECOVERY, MAV_MODE_PROPERTY_NOT_USER_SELECTABLE },
    [BF_MAV_MODE_GUIDED]    = { "Guided",    MAV_STANDARD_MODE_NON_STANDARD,  BF_MAV_GUIDED_PROPERTIES },
    // Takeoff needs a target altitude, so only MAV_CMD_NAV_TAKEOFF enters it
    [BF_MAV_MODE_TAKEOFF]   = { "Takeoff",   MAV_STANDARD_MODE_TAKEOFF,       MAV_MODE_PROPERTY_NOT_USER_SELECTABLE },
    [BF_MAV_MODE_LAND]      = { "Land",      MAV_STANDARD_MODE_LAND,          BF_MAV_LAND_PROPERTIES },
    // common.xml has no standard mode for an automatic hold. POSITION_HOLD is the manual position mode.
    [BF_MAV_MODE_HOLD]      = { "Hold",      MAV_STANDARD_MODE_NON_STANDARD,  BF_MAV_GUIDED_PROPERTIES },
};

static mavlink_message_t mavMsg;
static uint8_t mavBuffer[MAVLINK_MAX_PACKET_LEN];

static bool mavlinkTxDropped;
static uint16_t mavlinkTxReserve;

// The port overwrites queued bytes when full, so a frame that does not fit is dropped whole
static void mavlinkSerialWrite(uint8_t * buf, uint16_t length)
{
    if (serialTxBytesFree(mavlinkPort) < length + mavlinkTxReserve) {
        mavlinkTxDropped = true;
        return;
    }
    for (int i = 0; i < length; i++) {
        serialWrite(mavlinkPort, buf[i]);
    }
}

// Pack-to-buffer + write helper shared with telemetry/mavlink_mission so the
// mission module reuses this file's static mavBuffer/mavlinkPort path.
void mavlinkSendMessage(mavlink_message_t *msg)
{
    if (!mavlinkPort) {
        return;
    }
    const uint16_t length = mavlink_msg_to_send_buffer(mavBuffer, msg);
    mavlinkSerialWrite(mavBuffer, length);
}

static int16_t headingOrScaledMilliAmpereHoursDrawn(void)
{
    if (isAmperageConfigured() && telemetryConfig()->mavlink_mah_as_heading_divisor > 0) {
        // In the Connex Prosight OSD, this goes between 0 and 999, so it will need to be scaled in that range.
        return getMAhDrawn() / telemetryConfig()->mavlink_mah_as_heading_divisor;
    }
    // heading Current heading in degrees, in compass units (0..360, 0=north)
    return DECIDEGREES_TO_DEGREES(attitude.values.yaw);
}

static void mavlinkSendStatusText(uint8_t severity, const char *text)
{
    // The packer copies the whole field width, so pad short strings out to it
    char textField[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN];
    strncpy(textField, text, sizeof(textField));
    mavlink_msg_statustext_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        severity, textField, 0, 0);
    const uint16_t msgLength = mavlink_msg_to_send_buffer(mavBuffer, &mavMsg);
    mavlinkSerialWrite(mavBuffer, msgLength);
}

static void mavlinkProcessArmingStatusText(void)
{
    const armingDisableFlags_e flags = getArmingDisableFlags();
    if (flags == lastArmingDisableFlags) {
        return;
    }
    if (flags != 0 && !mavlinkTxHasRoom(MAVLINK_NUM_NON_PAYLOAD_BYTES + MAVLINK_MSG_ID_STATUSTEXT_LEN)) {
        return;
    }
    lastArmingDisableFlags = flags;

    if (flags == 0) {
        return;
    }

    char text[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN] = "Arming disabled:";
    size_t pos = strlen(text);

    for (unsigned bit = 0; bit < ARMING_DISABLE_FLAGS_COUNT && pos < sizeof(text) - 1; bit++) {
        const armingDisableFlags_e thisFlag = (armingDisableFlags_e)(1u << bit);
        if (!(flags & thisFlag)) {
            continue;
        }
        const char *name = getArmingDisableFlagName(thisFlag);
        if (!name) {
            continue;
        }
        // Need room for " " + at least one char of the name; otherwise stop appending.
        if (sizeof(text) - 1 - pos < 2) {
            break;
        }
        text[pos++] = ' ';
        const size_t nameLen = strlen(name);
        const size_t maxCopy = sizeof(text) - 1 - pos;
        const size_t copyLen = (nameLen < maxCopy) ? nameLen : maxCopy;
        memcpy(text + pos, name, copyLen);
        pos += copyLen;
    }
    text[pos] = '\0';

    mavlinkSendStatusText(MAV_SEVERITY_NOTICE, text);
}

static void mavlinkSendSystemTime(void)
{
    uint64_t timeUnixUsec = 0;
#ifdef USE_RTC_TIME
    rtcTime_t rtcMs;
    if (rtcHasTime() && rtcGet(&rtcMs) && rtcMs > 0) {
        timeUnixUsec = (uint64_t)rtcMs * 1000ULL;
    }
#endif

    mavlink_msg_system_time_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        timeUnixUsec, millis());
    const uint16_t msgLength = mavlink_msg_to_send_buffer(mavBuffer, &mavMsg);
    mavlinkSerialWrite(mavBuffer, msgLength);
}

static void handleHeartbeatRx(const mavlink_message_t *msg, timeMs_t rxTimeMs)
{
    if (msg->compid == MAV_COMP_ID_TELEMETRY_RADIO) {
        return;
    }
    mavlink_heartbeat_t heartbeat;
    mavlink_msg_heartbeat_decode(msg, &heartbeat);
    if (heartbeat.type != MAV_TYPE_GCS || heartbeat.autopilot != MAV_AUTOPILOT_INVALID) {
        return;
    }
    const uint8_t configuredSysid = mavlinkGcsConfig()->sysid;
    if (configuredSysid != 0 && msg->sysid != configuredSysid) {
        return;
    }
    if (gcsSysid == 0 || (configuredSysid != 0 && gcsSysid != configuredSysid)) {
        gcsSysid = msg->sysid;
    }
    if (msg->sysid == gcsSysid) {
        gcsLastSeenMs = rxTimeMs;
    }
}

bool mavlinkGcsSeen(void)
{
    return gcsSysid != 0;
}

bool mavlinkGcsIsFresh(timeMs_t currentTimeMs)
{
    return mavlinkGcsSeen() && currentTimeMs - gcsLastSeenMs <= MAVLINK_GCS_TIMEOUT_MS;
}

bool mavlinkGcsLostFor(timeMs_t currentTimeMs, timeMs_t periodMs)
{
    return mavlinkGcsSeen() && currentTimeMs - gcsLastSeenMs > periodMs;
}

timeMs_t mavlinkGcsLastSeenMs(void)
{
    return gcsLastSeenMs;
}

bool mavlinkIsGcsSysid(uint32_t sysid)
{
    return mavlinkGcsSeen() && sysid == gcsSysid;
}

static void handlePing(const mavlink_message_t *msg)
{
    mavlink_ping_t ping;
    mavlink_msg_ping_decode(msg, &ping);

    // PING request per spec has target_system == 0 && target_component == 0;
    // non-zero target fields indicate a response, which we must not echo back.
    if (ping.target_system != 0 || ping.target_component != 0) {
        return;
    }

    mavlink_msg_ping_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        ping.time_usec,
        ping.seq,
        msg->sysid,
        msg->compid);
    const uint16_t msgLength = mavlink_msg_to_send_buffer(mavBuffer, &mavMsg);
    mavlinkSerialWrite(mavBuffer, msgLength);
}

static void handleTimesync(const mavlink_message_t *msg)
{
    mavlink_timesync_t timesync;
    mavlink_msg_timesync_decode(msg, &timesync);

    // tc1 == 0 marks a request; non-zero is a response we never solicited.
    if (timesync.tc1 != 0) {
        return;
    }

    // Accept broadcast or directed-to-us; ignore requests addressed to other systems.
    if ((timesync.target_system != 0 && timesync.target_system != MAVLINK_SYSTEM_ID) ||
        (timesync.target_component != 0 && timesync.target_component != MAVLINK_COMPONENT_ID)) {
        return;
    }

    mavlink_msg_timesync_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        (int64_t)micros() * 1000LL,
        timesync.ts1,
        msg->sysid,
        msg->compid);
    const uint16_t msgLength = mavlink_msg_to_send_buffer(mavBuffer, &mavMsg);
    mavlinkSerialWrite(mavBuffer, msgLength);
}

static void mavlinkSendCommandAck(uint16_t command, uint8_t result,
    uint8_t targetSystem, uint8_t targetComponent)
{
    mavlink_msg_command_ack_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        command, result, 0, 0, targetSystem, targetComponent);
    const uint16_t msgLength = mavlink_msg_to_send_buffer(mavBuffer, &mavMsg);
    mavlinkSerialWrite(mavBuffer, msgLength);
}

static void mavlinkSendAutopilotVersion(void)
{
    uint64_t capabilities = MAV_PROTOCOL_CAPABILITY_MAVLINK2 | MAV_PROTOCOL_CAPABILITY_COMMAND_INT;
#if ENABLE_TELEMETRY_MAVLINK_MISSION
    capabilities |= MAV_PROTOCOL_CAPABILITY_MISSION_INT;
#endif
#if ENABLE_TELEMETRY_MAVLINK_PARAM
    capabilities |= MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_BYTEWISE;
#endif
    const uint32_t flightSwVersion =
        ((uint32_t)(FC_VERSION_YEAR - FC_CALVER_BASE_YEAR) << 24) |
        ((uint32_t)FC_VERSION_MONTH << 16) |
        ((uint32_t)FC_VERSION_PATCH_LEVEL << 8);

    const uint8_t emptyCustom[8] = {0};
    uint8_t uid2[18] = {0};
    const uint32_t uidWords[3] = { U_ID_0, U_ID_1, U_ID_2 };
    memcpy(uid2, uidWords, sizeof(uidWords));

    mavlink_msg_autopilot_version_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        capabilities,
        flightSwVersion,
        0,
        0,
        0,
        emptyCustom,
        emptyCustom,
        emptyCustom,
        0,
        0,
        ((uint64_t)U_ID_0 << 32) | U_ID_1,
        uid2);
    const uint16_t msgLength = mavlink_msg_to_send_buffer(mavBuffer, &mavMsg);
    mavlinkSerialWrite(mavBuffer, msgLength);
}

static void mavlinkSendProtocolVersion(void)
{
    const uint8_t emptyHash[8] = {0};
    mavlink_msg_protocol_version_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        200, 100, 200, emptyHash, emptyHash);
    const uint16_t msgLength = mavlink_msg_to_send_buffer(mavBuffer, &mavMsg);
    mavlinkSerialWrite(mavBuffer, msgLength);
}

static void mavlinkSendComponentInformation(void)
{
    mavlink_msg_component_information_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        millis(), 0, NULL, 0, NULL); // NULL zero-fills the URI fields
    const uint16_t msgLength = mavlink_msg_to_send_buffer(mavBuffer, &mavMsg);
    mavlinkSerialWrite(mavBuffer, msgLength);
}

#if ENABLE_FLIGHT_PLAN
static bool guidedHold;
#endif

static uint32_t mavlinkComputeCustomMode(void)
{
    if (FLIGHT_MODE(FAILSAFE_MODE) || failsafeIsActive()) {
        return BF_MAV_MODE_FAILSAFE;
    }
    if (FLIGHT_MODE(GPS_RESCUE_MODE) || flightPlanNavIsRescuePlanActive()) {
        return BF_MAV_MODE_RTL;
    }
    if (FLIGHT_MODE(AUTOPILOT_MODE)) {
#if ENABLE_FLIGHT_PLAN
        // A wing's geofence landing is not a guided plan, so this comes before that check.
        if (flightPlanNavIsGuidedLanding()) {
            return BF_MAV_MODE_LAND;
        }
        if (flightPlanNavIsGuided()) {
            if (flightPlanNavIsTakingOff()) {
                return BF_MAV_MODE_TAKEOFF;
            }
            return guidedHold ? BF_MAV_MODE_HOLD : BF_MAV_MODE_GUIDED;
        }
#endif
        return BF_MAV_MODE_AUTOPILOT;
    }
    if (FLIGHT_MODE(POS_HOLD_MODE)) {
        return BF_MAV_MODE_POS_HOLD;
    }
    if (FLIGHT_MODE(ALT_HOLD_MODE)) {
        return BF_MAV_MODE_ALT_HOLD;
    }
    if (ARMING_FLAG(ARMED) && !wasThrottleRaised()) {
        if (IS_RC_MODE_ACTIVE(BOXPOSHOLD)) {
            return BF_MAV_MODE_POS_HOLD;
        }
        if (IS_RC_MODE_ACTIVE(BOXALTHOLD)) {
            return BF_MAV_MODE_ALT_HOLD;
        }
    }
    if (FLIGHT_MODE(HORIZON_MODE)) {
        return BF_MAV_MODE_HORIZON;
    }
    if (FLIGHT_MODE(ANGLE_MODE)) {
        return BF_MAV_MODE_ANGLE;
    }
    return BF_MAV_MODE_ACRO;
}

static void mavlinkSendAvailableMode(uint8_t modeIndex)
{
    if (modeIndex < 1 || modeIndex > BF_MAV_MODE_COUNT) {
        return;
    }
    const uint8_t idx0 = modeIndex - 1;
    const bfMavModeDescriptor_t *desc = &bfMavModeDescriptors[idx0];
    // The packer copies the whole field width, so pad the name out to it
    char modeName[MAVLINK_MSG_AVAILABLE_MODES_FIELD_MODE_NAME_LEN];
    strncpy(modeName, desc->name, sizeof(modeName));

    mavlink_msg_available_modes_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        BF_MAV_MODE_COUNT,
        modeIndex,
        desc->standardMode,
        idx0,
        desc->properties,
        modeName,
        BF_MAV_MODES_SEQ);
    const uint16_t msgLength = mavlink_msg_to_send_buffer(mavBuffer, &mavMsg);
    mavlinkSerialWrite(mavBuffer, msgLength);
}

static uint8_t nextAvailableModeIndex;

static void mavlinkSendAvailableModesMonitor(void)
{
    mavlink_msg_available_modes_monitor_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg, BF_MAV_MODES_SEQ);
    const uint16_t msgLength = mavlink_msg_to_send_buffer(mavBuffer, &mavMsg);
    mavlinkSerialWrite(mavBuffer, msgLength);
}

// COMMAND_LONG params arrive as floats from an external GCS. Casting NaN/inf or
// out-of-range values to integer types is undefined behaviour, so validate first.
static bool cmdParamToUint32(float f, uint32_t maxValue, uint32_t *out)
{
    if (!floatIsFinite(f) || f < 0.0f) {
        return false;
    }
    if ((double)f > (double)maxValue) {
        return false;
    }
    *out = (uint32_t)f;
    return true;
}

typedef struct mavlinkCommand_s {
    uint16_t command;
    float param[7];
    bool hasLatLon;
    int32_t lat1e7;
    int32_t lon1e7;
    bool hasAlt;
    int32_t altCm;              // AMSL
    bool relativeAltFrame;
    uint8_t positionResult;     // MAV_RESULT for a position that was sent but cannot be used
    uint32_t senderSysid;
} mavlinkCommand_t;

static int32_t getMessageUpdateInterval(uint32_t messageId);
static bool mavlinkSendStreamMessage(uint32_t messageId);
static void mavlinkSendMessageInterval(uint32_t messageId)
{
    uint16_t msgLength;
    int32_t updateIntervalUs;

    updateIntervalUs = getMessageUpdateInterval(messageId);
    mavlink_msg_message_interval_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg, messageId, updateIntervalUs);
    msgLength = mavlink_msg_to_send_buffer(mavBuffer, &mavMsg);
    mavlinkSerialWrite(mavBuffer, msgLength);
}

static uint8_t handleRequestMessage(float param1, float param2)
{
    uint32_t messageId;
    if (!cmdParamToUint32(param1, UINT32_MAX, &messageId)) {
        return MAV_RESULT_DENIED;
    }

    mavlinkTxDropped = false;
    uint8_t result;
    switch (messageId) {
    case MAVLINK_MSG_ID_AUTOPILOT_VERSION:
        mavlinkSendAutopilotVersion();
        result = MAV_RESULT_ACCEPTED;
        break;
    case MAVLINK_MSG_ID_PROTOCOL_VERSION:
        mavlinkSendProtocolVersion();
        result = MAV_RESULT_ACCEPTED;
        break;
    case MAVLINK_MSG_ID_COMPONENT_INFORMATION:
        mavlinkSendComponentInformation();
        result = MAV_RESULT_ACCEPTED;
        break;
    case MAVLINK_MSG_ID_AVAILABLE_MODES: {
        uint32_t modeIndex;
        if (!cmdParamToUint32(param2, BF_MAV_MODE_COUNT, &modeIndex)) {
            result = MAV_RESULT_DENIED;
            break;
        }
        if (modeIndex == 0) {
            nextAvailableModeIndex = 1;
        } else {
            mavlinkSendAvailableMode((uint8_t)modeIndex);
        }
        result = MAV_RESULT_ACCEPTED;
        break;
    }
    case MAVLINK_MSG_ID_AVAILABLE_MODES_MONITOR:
        mavlinkSendAvailableModesMonitor();
        result = MAV_RESULT_ACCEPTED;
        break;
    case MAVLINK_MSG_ID_MESSAGE_INTERVAL: {
        uint32_t msgId;
        if (!cmdParamToUint32(param2, UINT32_MAX, &msgId)) {
            result = MAV_RESULT_DENIED;
            break;
        }
        mavlinkSendMessageInterval(msgId);
        result = MAV_RESULT_ACCEPTED;
        break;
    }
#ifdef USE_GPS
    case MAVLINK_MSG_ID_HOME_POSITION:
    case MAVLINK_MSG_ID_GPS_GLOBAL_ORIGIN:
        result = (STATE(GPS_FIX_HOME) && mavlinkSendStreamMessage(messageId)) ? MAV_RESULT_ACCEPTED : MAV_RESULT_FAILED;
        break;
#endif
    default:
        result = mavlinkSendStreamMessage(messageId) ? MAV_RESULT_ACCEPTED : MAV_RESULT_UNSUPPORTED;
        break;
    }
    if (result == MAV_RESULT_ACCEPTED && mavlinkTxDropped) {
        result = MAV_RESULT_TEMPORARILY_REJECTED;
    }
    return result;
}

static bool setMessageUpdateInterval(uint32_t id, uint32_t intervalMs);
static uint8_t handleSetMessageInterval(float param1, float param2)
{
    uint32_t msgId;
    bool success = false;

    if (!cmdParamToUint32(param1, UINT32_MAX, &msgId) || !floatIsFinite(param2)) {
        return MAV_RESULT_DENIED;
    }

    if (param2 < 0.0f) {
        // Disable message per MAVLink spec (param2 < 0 means disable)
        success = setMessageUpdateInterval(msgId, UINT32_MAX);
    } else if (param2 == 0.0f) {
        // param2 == 0 means "request default rate" per MAVLink spec
        success = setMessageUpdateInterval(msgId, 0);
    } else {
        // MESSAGE_INTERVAL reports the interval as int32 microseconds
        uint32_t intervalUs;
        if (!cmdParamToUint32(param2, INT32_MAX, &intervalUs)) {
            return MAV_RESULT_DENIED;
        }
        success = setMessageUpdateInterval(msgId, MAX(intervalUs / 1000, 1U));
    }
    return success ? MAV_RESULT_ACCEPTED : MAV_RESULT_DENIED;
}

#if ENABLE_TELEMETRY_MAVLINK_PARAM
static uint8_t handlePreflightStorage(float param1)
{
    if (param1 != PARAM_WRITE_PERSISTENT) {
        return MAV_RESULT_DENIED;
    }
    if (ARMING_FLAG(ARMED)) {
        return MAV_RESULT_TEMPORARILY_REJECTED;
    }
    saveConfigAndNotify();
    return MAV_RESULT_ACCEPTED;
}
#endif

static uint8_t handleRequestAutopilotCapabilities(float param1)
{
    // Spec: param1 is MAV_BOOL — 1 = send AUTOPILOT_VERSION, 0 = ignore.
    uint32_t request;
    if (!cmdParamToUint32(param1, 1, &request)) {
        return MAV_RESULT_DENIED;
    }
    if (request == 1) {
        mavlinkSendAutopilotVersion();
    }
    return MAV_RESULT_ACCEPTED;
}

#if ENABLE_TELEMETRY_MAVLINK_COMMANDS
// Reboot is deferred until after the COMMAND_ACK has been flushed, so the GCS
// receives the acknowledgement before the link drops.
typedef enum {
    MAVLINK_REBOOT_NONE,
    MAVLINK_REBOOT_FIRMWARE,
    MAVLINK_REBOOT_BOOTLOADER,
} mavlinkReboot_e;

static mavlinkReboot_e mavlinkRebootRequested = MAVLINK_REBOOT_NONE;
static mavlinkReboot_e mavlinkRebootPending = MAVLINK_REBOOT_NONE;

#if ENABLE_FLIGHT_PLAN
// Guided flight hands the craft to the flight plan executor, which flies only once airborne
static uint8_t guidedReadiness(void)
{
    if (!ARMING_FLAG(ARMED) || !wasThrottleRaised() || !sensors(SENSOR_ACC) || !STATE(GPS_FIX) || !isAltitudeAvailable()) {
        return MAV_RESULT_TEMPORARILY_REJECTED;
    }
    return MAV_RESULT_ACCEPTED;
}

static waypoint_t guidedWaypoint(const mavlinkCommand_t *cmd, waypointType_e type)
{
    const bool hasLatLon = cmd && cmd->hasLatLon;
    const bool hasAlt = cmd && cmd->hasAlt;
    return (waypoint_t) {
        .latitude = hasLatLon ? cmd->lat1e7 : gpsSol.llh.lat,
        .longitude = hasLatLon ? cmd->lon1e7 : gpsSol.llh.lon,
        .altitude = hasAlt ? cmd->altCm : gpsSol.llh.altCm,
        .duration = (type == WAYPOINT_TYPE_HOLD) ? UINT16_MAX : 0,
        .type = type,
    };
}

// A guided plan replaces a failsafe plan at once, so during a failsafe only the GCS can send one,
// and only when the failsafe can end
static bool gcsMayTakeOver(uint32_t senderSysid)
{
    if (!flightPlanNavMayReplacePlan()) {
        return false;
    }
    if (!failsafeIsActive()) {
        return true;
    }
#if ENABLE_REMOTE_ARM || ENABLE_MAVLINK_GCS_FAILSAFE
    return mavlinkIsGcsSysid(senderSysid) && failsafeCanRecover();
#else
    UNUSED(senderSysid);
    return false;
#endif
}

static uint8_t engageGuided(const waypoint_t *wps, uint8_t count, float orbitRadiusM, uint32_t senderSysid)
{
    if (!gcsMayTakeOver(senderSysid) || !flightPlanNavSetGuidedPlan(wps, count, orbitRadiusM)) {
        return MAV_RESULT_TEMPORARILY_REJECTED;
    }
    guidedHold = false;
    if (failsafeIsActive()) {
        failsafeRequestRecovery();
    }
    rcModeClearExternalOverrides();
    rcModeSetExternalOverride(BOXAUTOPILOT, true);
    return MAV_RESULT_ACCEPTED;
}

static uint8_t flyGuided(const waypoint_t *wp, float orbitRadiusM, uint32_t senderSysid)
{
    const uint8_t ready = guidedReadiness();
    if (ready != MAV_RESULT_ACCEPTED) {
        return ready;
    }
    return engageGuided(wp, 1, orbitRadiusM, senderSysid);
}

static uint8_t holdHere(uint32_t senderSysid)
{
    const waypoint_t here = guidedWaypoint(NULL, WAYPOINT_TYPE_HOLD);
    const uint8_t result = flyGuided(&here, 0.0f, senderSysid);
    if (result == MAV_RESULT_ACCEPTED) {
        guidedHold = true;
    }
    return result;
}
#endif

#if MAVLINK_GROUND_START
typedef enum {
    GROUND_START_NONE,
    GROUND_START_TAKEOFF,
    GROUND_START_MISSION,
} groundStart_e;

static struct {
    groundStart_e kind;
    int32_t altCm;
    uint8_t firstItem;
    uint32_t senderSysid;
    timeMs_t deadlineMs;
    timeUs_t lastDisarmUs;
    uint16_t flightModes;
} pendingStart;

// MISSION_START does not arm. On the ground it leaves a request, which only an arm command from
// the same ground station uses. Any other arm, as with the arm switch, does not start the mission.
#define MISSION_REQUEST_TIMEOUT_MS 30000

static struct {
    bool active;
    uint8_t firstIndex;
    uint8_t missionRevision;
    uint16_t flightModes;
    uint32_t senderSysid;
    timeMs_t deadlineMs;
} missionRequest;

static void cancelPendingStart(void)
{
    pendingStart.kind = GROUND_START_NONE;
}

static bool pendingStartLive(void)
{
    return pendingStart.kind != GROUND_START_NONE && ARMING_FLAG(ARMED) && getLastDisarmTimeUs() == pendingStart.lastDisarmUs;
}

static bool sticksFromGcsNeutral(void)
{
#ifdef USE_SERIALRX_MAVLINK
    return mavlinkRxOnGcsNeutral();
#else
    return false;
#endif
}

static bool pilotHasThrottle(void)
{
    return !sticksFromGcsNeutral() && calculateThrottleStatus() != THROTTLE_LOW;
}

static void sendStartText(groundStart_e kind, const char *verdict, const char *reason)
{
    char text[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN + 1];
    strcpy(text, kind == GROUND_START_MISSION ? "Mission " : "Takeoff ");
    strcat(text, verdict);
    if (reason) {
        strcat(text, ": ");
        strcat(text, reason);
    }
    mavlinkSendStatusText(MAV_SEVERITY_CRITICAL, text);
}

static void cancelMissionRequest(const char *reason)
{
    if (missionRequest.active) {
        missionRequest.active = false;
        sendStartText(GROUND_START_MISSION, "cancelled", reason);
    }
}

static void updateMissionRequest(timeMs_t nowMs)
{
    if (!missionRequest.active) {
        return;
    }
    if (ARMING_FLAG(ARMED)) {
        cancelMissionRequest("armed elsewhere");
    } else if (flightPlanNavGetMissionRevision() != missionRequest.missionRevision) {
        cancelMissionRequest("mission changed");
    } else if (flightModeFlags != missionRequest.flightModes) {
        cancelMissionRequest("mode changed");
    } else if (mavlinkIsGcsSysid(missionRequest.senderSysid) && !mavlinkGcsIsFresh(nowMs)) {
        cancelMissionRequest("link lost");
    } else if (cmpTimeMs(nowMs, missionRequest.deadlineMs) >= 0) {
        cancelMissionRequest("not armed in time");
    }
}

static uint8_t startRequestedMission(void);

static uint8_t refuseStart(groundStart_e kind, uint8_t result, const char *reason)
{
    sendStartText(kind, "denied", reason);
    return result;
}

static void abortGroundStart(const char *verdict, const char *reason)
{
    const groundStart_e kind = pendingStart.kind;
    cancelPendingStart();
    if (pilotHasThrottle()) {
        return;
    }
    disarm(DISARM_REASON_SERIAL_COMMAND);
    sendStartText(kind, verdict, reason);
}

static void stopPendingStartForModeChange(void)
{
    if (pendingStart.kind == GROUND_START_NONE) {
        return;
    }
    if (sticksFromGcsNeutral()) {
        abortGroundStart("cancelled", "no stick input");
    } else {
        cancelPendingStart();
    }
}
#endif

// Map a Betaflight custom_mode (bfMavMode_e) onto the box-mode override. ACRO
// clears the override (manual flight); every other selectable mode forces exactly
// one box active. GUIDED and HOLD hold and LAND lands where the craft is.
static uint8_t applyMavCustomMode(uint32_t customMode, uint32_t senderSysid)
{
#if ENABLE_FLIGHT_PLAN
    if (customMode == BF_MAV_MODE_GUIDED) {
        const waypoint_t here = guidedWaypoint(NULL, WAYPOINT_TYPE_HOLD);
        return flyGuided(&here, 0.0f, senderSysid);
    }
    if (customMode == BF_MAV_MODE_HOLD) {
        return holdHere(senderSysid);
    }
#ifndef USE_WING
    if (customMode == BF_MAV_MODE_LAND) {
        const waypoint_t here = guidedWaypoint(NULL, WAYPOINT_TYPE_LAND);
        return flyGuided(&here, 0.0f, senderSysid);
    }
#endif
#else
    UNUSED(senderSysid);
#endif
    // Resolve the target box first: a rejected mode must leave any active
    // override (e.g. an in-progress GPS Rescue) untouched.
    bool manual = false;
    boxId_e box = BOXANGLE;
    switch ((bfMavMode_e)customMode) {
    case BF_MAV_MODE_ACRO:
        manual = true;
        break;
    case BF_MAV_MODE_ANGLE:
        box = BOXANGLE;
        break;
    case BF_MAV_MODE_HORIZON:
        box = BOXHORIZON;
        break;
    case BF_MAV_MODE_ALT_HOLD:
        box = BOXALTHOLD;
        break;
    case BF_MAV_MODE_POS_HOLD:
        box = BOXPOSHOLD;
        break;
    case BF_MAV_MODE_AUTOPILOT:
        box = BOXAUTOPILOT;
        break;
    case BF_MAV_MODE_RTL:
        box = BOXGPSRESCUE;
        break;
    case BF_MAV_MODE_FAILSAFE:
    default:
        return MAV_RESULT_DENIED;
    }
    if (!manual && !ARMING_FLAG(ARMED) && (box == BOXGPSRESCUE || modeBlocksArming(box))) {
        return MAV_RESULT_TEMPORARILY_REJECTED;
    }

#if ENABLE_FLIGHT_PLAN
    if (box == BOXAUTOPILOT) {
        flightPlanNavLeaveGuided();
    } else {
        flightPlanNavCancelGuided();
    }
#endif
    rcModeClearExternalOverrides();
    if (!manual) {
        rcModeSetExternalOverride(box, true);
    }
    if (box == BOXALTHOLD || box == BOXPOSHOLD) {
        rcModeSetExternalOverride(BOXANGLE, true);
    }
    return MAV_RESULT_ACCEPTED;
}

#if ENABLE_REMOTE_ARM
static bool mavlinkMayArm(void)
{
    if (mavlinkRebootPending != MAVLINK_REBOOT_NONE) {
        return false;
    }
    if (isArmingDisabled()) {
        // Clear the de-dup so that the next stream sends the arming-disabled reasons again
        lastArmingDisableFlags = 0;
        return false;
    }
    return true;
}

static bool mavlinkTryArm(void)
{
    if (!mavlinkMayArm()) {
        return false;
    }
    tryArm();
    return ARMING_FLAG(ARMED);
}

static bool gcsNeutralCannotFlyMode(void)
{
#ifdef USE_SERIALRX_MAVLINK
    return mavlinkRxOnGcsNeutral() && !IS_RC_MODE_ACTIVE(BOXAUTOPILOT) && !IS_RC_MODE_ACTIVE(BOXPOSHOLD);
#else
    return false;
#endif
}
#endif

static uint8_t handleArmDisarm(float param1, uint32_t senderSysid)
{
    uint32_t arm;
    if (!cmdParamToUint32(param1, 1, &arm)) {
        return MAV_RESULT_DENIED;
    }

    if (arm == 0) {
        // Disarm is always honoured.
#if MAVLINK_GROUND_START
        cancelMissionRequest("disarmed");
#endif
        disarm(DISARM_REASON_SERIAL_COMMAND);
        return MAV_RESULT_ACCEPTED;
    }

#if ENABLE_REMOTE_ARM
    if (ARMING_FLAG(ARMED)) {
        return MAV_RESULT_ACCEPTED;
    }
#if MAVLINK_GROUND_START
    updateMissionRequest(millis());
    if (missionRequest.active && missionRequest.senderSysid == senderSysid) {
        return startRequestedMission();
    }
#else
    UNUSED(senderSysid);
#endif
    if (gcsNeutralCannotFlyMode()) {
        mavlinkSendStatusText(MAV_SEVERITY_CRITICAL, "Arming denied: no stick input");
        return MAV_RESULT_TEMPORARILY_REJECTED;
    }
    // Routes through the normal arming path — every arming-disable guard applies.
    return mavlinkTryArm() ? MAV_RESULT_ACCEPTED : MAV_RESULT_TEMPORARILY_REJECTED;
#else
    UNUSED(senderSysid);
    // Remote arming is opt-in at compile time (ENABLE_REMOTE_ARM).
    return MAV_RESULT_UNSUPPORTED;
#endif
}

static uint8_t selectMavCustomMode(uint32_t customMode, uint32_t senderSysid)
{
    const uint8_t result = applyMavCustomMode(customMode, senderSysid);
    if (result != MAV_RESULT_ACCEPTED) {
        return result;
    }
#if MAVLINK_GROUND_START
    cancelMissionRequest("mode changed");
    stopPendingStartForModeChange();
#endif
#if ENABLE_REMOTE_ARM || ENABLE_MAVLINK_GCS_FAILSAFE
    if (mavlinkIsGcsSysid(senderSysid)) {
        failsafeRequestRecovery();
    }
#else
    UNUSED(senderSysid);
#endif
    return MAV_RESULT_ACCEPTED;
}

static uint8_t handleSetMode(float baseModeF, float customModeF, uint32_t senderSysid)
{
    uint32_t baseMode, customMode;
    if (!cmdParamToUint32(baseModeF, 0xFF, &baseMode) ||
        !cmdParamToUint32(customModeF, BF_MAV_MODE_COUNT - 1, &customMode)) {
        return MAV_RESULT_DENIED;
    }
    // We only support selecting a Betaflight mode via custom_mode.
    if (!(baseMode & MAV_MODE_FLAG_CUSTOM_MODE_ENABLED)) {
        return MAV_RESULT_DENIED;
    }
    return selectMavCustomMode(customMode, senderSysid);
}

static uint8_t handleSetStandardMode(float standardModeF, uint32_t senderSysid)
{
    uint32_t standardMode;
    if (!cmdParamToUint32(standardModeF, UINT8_MAX, &standardMode) || standardMode == MAV_STANDARD_MODE_NON_STANDARD) {
        return MAV_RESULT_DENIED;
    }
    for (uint32_t mode = 0; mode < BF_MAV_MODE_COUNT; mode++) {
        const bfMavModeDescriptor_t *desc = &bfMavModeDescriptors[mode];
        if (desc->standardMode == standardMode && !(desc->properties & MAV_MODE_PROPERTY_NOT_USER_SELECTABLE)) {
            return selectMavCustomMode(mode, senderSysid);
        }
    }
    return MAV_RESULT_FAILED;
}

static uint8_t handleSetHome(const mavlinkCommand_t *cmd)
{
#ifdef USE_GPS
    uint32_t useCurrent;
    if (!cmdParamToUint32(cmd->param[0], 1, &useCurrent)) {
        return MAV_RESULT_DENIED;
    }

    if (useCurrent) {
        if (!STATE(GPS_FIX)) {
            return MAV_RESULT_TEMPORARILY_REJECTED;
        }
        GPS_reset_home_position();
        return MAV_RESULT_ACCEPTED;
    }

    if (cmd->relativeAltFrame) {
        return MAV_RESULT_DENIED;
    }
    if (cmd->positionResult != MAV_RESULT_ACCEPTED) {
        return cmd->positionResult;
    }
    if (!cmd->hasLatLon || !cmd->hasAlt) {
        return MAV_RESULT_DENIED;
    }
    GPS_home_llh.lat = cmd->lat1e7;
    GPS_home_llh.lon = cmd->lon1e7;
    GPS_home_llh.altCm = cmd->altCm;
    ENABLE_STATE(GPS_FIX_HOME);
    return MAV_RESULT_ACCEPTED;
#else
    UNUSED(cmd);
    return MAV_RESULT_UNSUPPORTED;
#endif
}

#if ENABLE_FLIGHT_PLAN
static uint8_t handleNavLand(const mavlinkCommand_t *cmd)
{
#ifdef USE_WING
    UNUSED(cmd);
    return MAV_RESULT_UNSUPPORTED;
#else
    if (cmd->positionResult != MAV_RESULT_ACCEPTED) {
        return cmd->positionResult;
    }
    waypoint_t wp = guidedWaypoint(cmd, WAYPOINT_TYPE_LAND);
    // The landing detects touchdown, so it flies there at the height it is at
    wp.altitude = gpsSol.llh.altCm;
    return flyGuided(&wp, 0.0f, cmd->senderSysid);
#endif
}

static uint8_t engageMission(bool started)
{
    if (!started) {
        return MAV_RESULT_DENIED;
    }
    if (failsafeIsActive()) {
        failsafeRequestRecovery();
    }
    rcModeClearExternalOverrides();
    rcModeSetExternalOverride(BOXAUTOPILOT, true);
    return MAV_RESULT_ACCEPTED;
}

#if MAVLINK_GROUND_START
#define TAKEOFF_MIN_CLIMB_CM 100
#define GROUND_START_POSITION_TIMEOUT_MS 5000

static bool takeoffHomeReady(void)
{
    if (ARMING_FLAG(ARMED)) {
        return STATE(GPS_FIX_HOME);
    }
    return gpsSol.numSat >= gnssGetMinSats();
}

// The arm drops the GPS course heading, so on the ground only a compass gives one
static bool groundHeadingAvailable(void)
{
    if (!positionEstimatorIsHeadingRequired()) {
        return true;
    }
#ifdef USE_MAG
    return compassEnabledAndCalibrated();
#else
    return false;
#endif
}

static uint8_t takeoffReadiness(groundStart_e kind, int32_t targetAltCm)
{
    if (!sensors(SENSOR_ACC) || !isAltitudeAvailable()) {
        return refuseStart(kind, MAV_RESULT_TEMPORARILY_REJECTED, "no altitude");
    }
    if (!STATE(GPS_FIX)) {
        return refuseStart(kind, MAV_RESULT_TEMPORARILY_REJECTED, "no GPS fix");
    }
    if (!takeoffHomeReady()) {
        return refuseStart(kind, MAV_RESULT_TEMPORARILY_REJECTED, "no home position");
    }
    if (!ARMING_FLAG(ARMED) && !groundHeadingAvailable()) {
        return refuseStart(kind, MAV_RESULT_DENIED, "no heading");
    }
    // The position and altitude estimates start or reset with the arm, so a start from disarmed waits for them after arming
    if (ARMING_FLAG(ARMED) && !posHoldReady()) {
        return refuseStart(kind, MAV_RESULT_TEMPORARILY_REJECTED, "no position");
    }
    if (!autopilotAltitudeControlAvailable() || !autopilotPositionControlAvailable() || autopilotFixedHoverThrottle(autopilotConfig()->hoverThrottle) == 0) {
        return refuseStart(kind, MAV_RESULT_DENIED, "autopilot not set up");
    }
    if (targetAltCm < gpsSol.llh.altCm + TAKEOFF_MIN_CLIMB_CM) {
        return refuseStart(kind, MAV_RESULT_DENIED, "altitude too low");
    }
    return MAV_RESULT_ACCEPTED;
}

static uint8_t beginTakeoff(int32_t altCm, uint32_t senderSysid)
{
    waypoint_t plan[] = { guidedWaypoint(NULL, WAYPOINT_TYPE_TAKEOFF), guidedWaypoint(NULL, WAYPOINT_TYPE_HOLD) };
    plan[0].altitude = altCm;
    plan[1].altitude = altCm;
    const uint8_t result = engageGuided(plan, ARRAYLEN(plan), 0.0f, senderSysid);
    if (result == MAV_RESULT_ACCEPTED) {
        setThrottleRaised();
    }
    return result;
}

static uint8_t beginGroundStart(void)
{
    if (pendingStart.kind == GROUND_START_TAKEOFF) {
        const uint8_t ready = takeoffReadiness(GROUND_START_TAKEOFF, pendingStart.altCm);
        return ready == MAV_RESULT_ACCEPTED ? beginTakeoff(pendingStart.altCm, pendingStart.senderSysid) : ready;
    }
    int32_t takeoffAltCm;
    if (!flightPlanNavMissionTakeoffAltitude(pendingStart.firstItem, &takeoffAltCm)) {
        return refuseStart(GROUND_START_MISSION, MAV_RESULT_TEMPORARILY_REJECTED, "no takeoff item");
    }
    const uint8_t ready = takeoffReadiness(GROUND_START_MISSION, takeoffAltCm);
    if (ready != MAV_RESULT_ACCEPTED) {
        return ready;
    }
    const uint8_t result = engageMission(flightPlanNavStartMission(pendingStart.firstItem));
    if (result == MAV_RESULT_ACCEPTED) {
        setThrottleRaised();
    }
    return result;
}

static uint8_t groundStart(groundStart_e kind, int32_t altCm, uint8_t firstItem, uint32_t senderSysid)
{
    pendingStart.kind = kind;
    pendingStart.altCm = altCm;
    pendingStart.firstItem = firstItem;
    pendingStart.senderSysid = senderSysid;
    if (ARMING_FLAG(ARMED)) {
        const uint8_t result = beginGroundStart();
        cancelPendingStart();
        return result;
    }
    if (!mavlinkTryArm()) {
        cancelPendingStart();
        if (isArmingDisabled()) {
            return MAV_RESULT_TEMPORARILY_REJECTED;
        }
        return refuseStart(kind, MAV_RESULT_TEMPORARILY_REJECTED, "arming failed");
    }
    missionRequest.active = false;
    pendingStart.deadlineMs = millis() + GROUND_START_POSITION_TIMEOUT_MS;
    pendingStart.lastDisarmUs = getLastDisarmTimeUs();
    pendingStart.flightModes = flightModeFlags;
    return MAV_RESULT_ACCEPTED;
}

static void updatePendingStart(timeMs_t nowMs)
{
    if (pendingStart.kind == GROUND_START_NONE) {
        return;
    }
    if (!pendingStartLive() || failsafeIsActive() || pilotHasThrottle()) {
        cancelPendingStart();
        return;
    }
    if (flightModeFlags != pendingStart.flightModes) {
        stopPendingStartForModeChange();
        return;
    }
    if (posHoldReady() && isAltitudeAvailable()) {
        if (beginGroundStart() == MAV_RESULT_ACCEPTED) {
            cancelPendingStart();
        } else {
            abortGroundStart("aborted", NULL);
        }
        return;
    }
    if (cmpTimeMs(nowMs, pendingStart.deadlineMs) >= 0) {
        abortGroundStart("aborted", "no position");
    }
}

static uint8_t repeatTakeoff(int32_t altCm)
{
    if (pendingStart.kind != GROUND_START_TAKEOFF) {
        abortGroundStart("cancelled", "new command");
        return MAV_RESULT_TEMPORARILY_REJECTED;
    }
    if (altCm < gpsSol.llh.altCm + TAKEOFF_MIN_CLIMB_CM) {
        abortGroundStart("cancelled", "altitude too low");
        return MAV_RESULT_DENIED;
    }
    pendingStart.altCm = altCm;
    return MAV_RESULT_ACCEPTED;
}

static mavlinkCommand_t resolveRelativeAltAgainstArmingHome(const mavlinkCommand_t *in)
{
    mavlinkCommand_t cmd = *in;
    if (ARMING_FLAG(ARMED) || !cmd.relativeAltFrame || cmd.positionResult == MAV_RESULT_DENIED || floatIsNan(cmd.param[6])) {
        return cmd;
    }
    if (STATE(GPS_FIX_HOME) && gpsConfig()->gps_set_home_point_once) {
        return cmd;
    }
    int32_t heightCm;
    if (mavlinkFrameAltToAmslCm(MAV_FRAME_GLOBAL, cmd.param[6], &heightCm) != MAVLINK_FRAME_ALT_OK) {
        return cmd;
    }
    cmd.altCm = gpsSol.llh.altCm + heightCm;
    cmd.hasAlt = true;
    cmd.positionResult = MAV_RESULT_ACCEPTED;
    return cmd;
}

static uint8_t handleNavTakeoff(const mavlinkCommand_t *in)
{
    const mavlinkCommand_t resolved = resolveRelativeAltAgainstArmingHome(in);
    const mavlinkCommand_t *cmd = &resolved;
    if (cmd->positionResult != MAV_RESULT_ACCEPTED) {
        return cmd->positionResult;
    }
    if (!cmd->hasAlt) {
        return MAV_RESULT_DENIED;
    }
    if (pendingStartLive()) {
        return repeatTakeoff(cmd->altCm);
    }
    if (flightPlanNavIsGuided() && flightPlanNavIsTakingOff()) {
        return MAV_RESULT_ACCEPTED;
    }
    if (wasThrottleRaised()) {
        waypoint_t hold = guidedWaypoint(NULL, WAYPOINT_TYPE_HOLD);
        hold.altitude = cmd->altCm;
        return flyGuided(&hold, 0.0f, cmd->senderSysid);
    }
    const uint8_t ready = takeoffReadiness(GROUND_START_TAKEOFF, cmd->altCm);
    if (ready != MAV_RESULT_ACCEPTED) {
        return ready;
    }
    return groundStart(GROUND_START_TAKEOFF, cmd->altCm, 0, cmd->senderSysid);
}

#endif

static uint8_t handleReposition(const mavlinkCommand_t *cmd)
{
    uint32_t flags;
    if (!cmdParamToUint32(cmd->param[1], UINT8_MAX, &flags)) {
        return MAV_RESULT_DENIED;
    }
    if (cmd->positionResult != MAV_RESULT_ACCEPTED) {
        return cmd->positionResult;
    }
    const bool guided = FLIGHT_MODE(AUTOPILOT_MODE) && flightPlanNavIsGuided();
    if (!(flags & MAV_DO_REPOSITION_FLAGS_CHANGE_MODE) && !guided) {
        return MAV_RESULT_DENIED;
    }
    const waypoint_t wp = guidedWaypoint(cmd, WAYPOINT_TYPE_HOLD);
    const uint8_t result = flyGuided(&wp, 0.0f, cmd->senderSysid);
    if (result == MAV_RESULT_ACCEPTED && floatIsFinite(cmd->param[0]) && cmd->param[0] > 0.0f) {
        flightPlanNavSetSpeedOverride(mavlinkSpeedToCmS(cmd->param[0]));
    }
    return result;
}

static uint8_t handlePauseContinue(float continueF, uint32_t senderSysid)
{
    uint32_t resume;
    if (!cmdParamToUint32(continueF, 1, &resume)) {
        return MAV_RESULT_DENIED;
    }
    if (resume) {
        return flightPlanNavResumeMission() ? MAV_RESULT_ACCEPTED : MAV_RESULT_DENIED;
    }
    return holdHere(senderSysid);
}

// Mission items include DO_CHANGE_SPEED items that are not stored as waypoints.
static bool missionItemToWaypointIndex(uint16_t seq, uint8_t *index)
{
#if ENABLE_TELEMETRY_MAVLINK_MISSION
    return mavMissionItemToWaypointIndex(seq, index);
#else
    // Without the mission protocol there are no speed items.
    if (seq >= flightPlanConfig()->waypointCount) {
        return false;
    }
    *index = seq;
    return true;
#endif
}

static uint16_t missionItemTotal(void)
{
#if ENABLE_TELEMETRY_MAVLINK_MISSION
    return mavMissionItemCount();
#else
    return flightPlanConfig()->waypointCount;
#endif
}

// An aborted mission holds position and does not run. In a failsafe a start from the ground station
// is not a repeat: it also ends the failsafe.
static bool missionUnderway(void)
{
    if (mavlinkMissionStartPending()) {
        return true;
    }
    return flightPlanNavIsFlyingMission() && flightPlanNavGetState() != FP_NAV_ABORTED && !failsafeIsActive();
}

#if MAVLINK_GROUND_START
static uint8_t groundMissionReadiness(uint8_t firstIndex, uint32_t senderSysid)
{
    int32_t takeoffAltCm;
    if (!flightPlanNavMissionTakeoffAltitude(firstIndex, &takeoffAltCm)) {
        return refuseStart(GROUND_START_MISSION, MAV_RESULT_TEMPORARILY_REJECTED, "no takeoff item");
    }
    const uint8_t ready = takeoffReadiness(GROUND_START_MISSION, takeoffAltCm);
    if (ready != MAV_RESULT_ACCEPTED) {
        return ready;
    }
    return gcsMayTakeOver(senderSysid) ? MAV_RESULT_ACCEPTED : MAV_RESULT_TEMPORARILY_REJECTED;
}

static uint8_t requestMission(uint8_t firstIndex, uint32_t senderSysid)
{
    if (!mavlinkMayArm()) {
        return MAV_RESULT_TEMPORARILY_REJECTED;
    }
    missionRequest.active = true;
    missionRequest.firstIndex = firstIndex;
    missionRequest.missionRevision = flightPlanNavGetMissionRevision();
    missionRequest.flightModes = flightModeFlags;
    missionRequest.senderSysid = senderSysid;
    missionRequest.deadlineMs = millis() + MISSION_REQUEST_TIMEOUT_MS;
    mavlinkSendStatusText(MAV_SEVERITY_NOTICE, "Mission ready: arm to start");
    return MAV_RESULT_ACCEPTED;
}

static uint8_t startRequestedMission(void)
{
    const uint8_t ready = groundMissionReadiness(missionRequest.firstIndex, missionRequest.senderSysid);
    if (ready != MAV_RESULT_ACCEPTED) {
        return ready;
    }
    return groundStart(GROUND_START_MISSION, 0, missionRequest.firstIndex, missionRequest.senderSysid);
}
#endif

static uint8_t handleMissionStart(float firstItemF, float lastItemF, uint32_t senderSysid)
{
    // 0 resumes at the current item, -1 restarts at the first one
    const bool restart = floatIsFinite(firstItemF) && firstItemF == -1.0f;
    uint32_t firstItem = 0;
    uint32_t lastItem;
    if (!restart && (!cmdParamToUint32(firstItemF, UINT16_MAX, &firstItem) || (float)firstItem != firstItemF)) {
        return MAV_RESULT_DENIED;
    }
    if (!cmdParamToUint32(lastItemF, UINT16_MAX, &lastItem) || (float)lastItem != lastItemF) {
        return MAV_RESULT_DENIED;
    }
    const uint16_t itemCount = missionItemTotal();
    if (itemCount == 0) {
        return MAV_RESULT_FAILED;
    }
    // The mission is flown to its end: the last item must be the mission's
    // last, or 0, which ground stations send for the whole mission.
    if (lastItem != 0 && lastItem + 1 != itemCount) {
        return MAV_RESULT_DENIED;
    }
    const bool resume = !restart && firstItem == 0;
    // Map the item seq first: the takeoff check and the start use the same waypoint.
    uint8_t firstIndex;
    if (resume) {
        const uint8_t missionIndex = flightPlanNavGetMissionIndex();
        firstIndex = missionIndex < flightPlanConfig()->waypointCount ? missionIndex : 0;
    } else if (!missionItemToWaypointIndex(firstItem, &firstIndex)) {
        return MAV_RESULT_DENIED;
    }
    if (missionUnderway()) {
        return MAV_RESULT_ACCEPTED;
    }
#if MAVLINK_GROUND_START
    if (pendingStartLive()) {
        return refuseStart(GROUND_START_MISSION, MAV_RESULT_TEMPORARILY_REJECTED, "takeoff underway");
    }
    int32_t takeoffAltCm;
    if (!ARMING_FLAG(ARMED) || (!wasThrottleRaised() && flightPlanNavMissionTakeoffAltitude(firstIndex, &takeoffAltCm))) {
        const uint8_t ready = groundMissionReadiness(firstIndex, senderSysid);
        if (ready != MAV_RESULT_ACCEPTED) {
            return ready;
        }
        return ARMING_FLAG(ARMED) ? groundStart(GROUND_START_MISSION, 0, firstIndex, senderSysid) : requestMission(firstIndex, senderSysid);
    }
#endif
    const uint8_t ready = guidedReadiness();
    if (ready != MAV_RESULT_ACCEPTED) {
        return ready;
    }
    if (!gcsMayTakeOver(senderSysid)) {
        return MAV_RESULT_TEMPORARILY_REJECTED;
    }
    return engageMission(resume ? flightPlanNavContinueMission() : flightPlanNavStartMission(firstIndex));
}

#if ENABLE_TELEMETRY_MAVLINK_MISSION
static uint8_t handleSetMissionCurrent(float seqF, float resetF)
{
    int32_t seq = -1;    // the current item
    if (!floatIsFinite(seqF) || seqF != -1.0f) {
        uint32_t item;
        if (!cmdParamToUint32(seqF, INT32_MAX, &item) || (float)item != seqF) {
            return MAV_RESULT_DENIED;
        }
        seq = item;
    }
    uint32_t reset;
    if (!cmdParamToUint32(resetF, 1, &reset) || (float)reset != resetF) {
        return MAV_RESULT_DENIED;
    }
    return mavMissionSetCurrent(seq, reset);
}
#endif

static uint8_t handleChangeSpeed(float speedType, float speedMps, float throttle)
{
    uint16_t speedCmS = 0;
    const mavlinkChangeSpeedResult_e decoded = mavlinkDecodeChangeSpeed(speedType, speedMps, throttle, &speedCmS);
    if (decoded >= MAVLINK_SPEED_INVALID_TYPE) {
        return MAV_RESULT_DENIED;
    }
    if (!ARMING_FLAG(ARMED)) {
        return MAV_RESULT_TEMPORARILY_REJECTED;
    }
    if (decoded == MAVLINK_SPEED_SET) {
        flightPlanNavSetSpeedOverride(speedCmS);
    } else if (decoded == MAVLINK_SPEED_DEFAULT) {
        flightPlanNavSetSpeedOverride(0);
    }
    return MAV_RESULT_ACCEPTED;
}

static uint8_t handleOrbit(const mavlinkCommand_t *cmd)
{
#ifdef USE_WING
    UNUSED(cmd);
    return MAV_RESULT_UNSUPPORTED;
#else
    const float radiusM = floatIsNan(cmd->param[0]) ? 0.0f : cmd->param[0];
    const float speedMps = cmd->param[1];
    const float orbitsRad = floatIsNan(cmd->param[3]) ? 0.0f : cmd->param[3];
    if (!floatIsFinite(radiusM) || (radiusM != 0.0f && fabsf(radiusM) < 1.0f) || !floatIsFinite(orbitsRad) || orbitsRad < 0.0f) {
        return MAV_RESULT_DENIED;
    }
    if (cmd->positionResult != MAV_RESULT_ACCEPTED) {
        return cmd->positionResult;
    }
    waypoint_t wp = guidedWaypoint(cmd, WAYPOINT_TYPE_HOLD);
    wp.pattern = WAYPOINT_PATTERN_ORBIT;
    // NaN (and any speed that is not above 0) is the default speed
    wp.speed = (floatIsFinite(speedMps) && speedMps > 0.0f) ? mavlinkSpeedToCmS(speedMps) : 0;
    if (orbitsRad > 0.0f) {
        const float periodDs = flightPlanNavGuidedOrbitPeriodDs(wp.speed, radiusM);
        wp.duration = (uint16_t)constrainf(orbitsRad / (2.0f * M_PIf) * periodDs, 1.0f, UINT16_MAX);
    }
    return flyGuided(&wp, radiusM, cmd->senderSysid);
#endif
}
#endif // ENABLE_FLIGHT_PLAN

static uint8_t handleRebootShutdown(float param1)
{
    // Refuse to reboot while armed.
    if (ARMING_FLAG(ARMED)) {
        return MAV_RESULT_TEMPORARILY_REJECTED;
    }

    uint32_t action;
    if (!cmdParamToUint32(param1, 3, &action)) {
        return MAV_RESULT_DENIED;
    }

    switch (action) {
    case 0:  // do nothing
        return MAV_RESULT_ACCEPTED;
    case 1:  // reboot autopilot
        mavlinkRebootRequested = MAVLINK_REBOOT_FIRMWARE;
        return MAV_RESULT_ACCEPTED;
    case 3:  // reboot autopilot and keep it in the bootloader
        mavlinkRebootRequested = MAVLINK_REBOOT_BOOTLOADER;
        return MAV_RESULT_ACCEPTED;
    default:
        return MAV_RESULT_UNSUPPORTED;
    }
}


#endif // ENABLE_TELEMETRY_MAVLINK_COMMANDS

// A mission ground start waits for a position fix with the waypoint index it
// was given. The mission store must not change until the start begins or ends.
bool mavlinkMissionStartPending(void)
{
#if MAVLINK_GROUND_START
    return pendingStart.kind == GROUND_START_MISSION && pendingStartLive();
#else
    return false;
#endif
}

static uint8_t mavlinkExecCommand(const mavlinkCommand_t *cmd)
{
    const float *param = cmd->param;
    switch (cmd->command) {
    case MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES:
        return handleRequestAutopilotCapabilities(param[0]);
    case MAV_CMD_REQUEST_MESSAGE:
        return handleRequestMessage(param[0], param[1]);
    case MAV_CMD_SET_MESSAGE_INTERVAL:
        return handleSetMessageInterval(param[0], param[1]);
#if ENABLE_TELEMETRY_MAVLINK_PARAM
    case MAV_CMD_PREFLIGHT_STORAGE:
        return handlePreflightStorage(param[0]);
#endif
#if ENABLE_TELEMETRY_MAVLINK_COMMANDS
    case MAV_CMD_COMPONENT_ARM_DISARM:
        return handleArmDisarm(param[0], cmd->senderSysid);
    case MAV_CMD_DO_SET_MODE:
        return handleSetMode(param[0], param[1], cmd->senderSysid);
    case MAV_CMD_DO_SET_STANDARD_MODE:
        return handleSetStandardMode(param[0], cmd->senderSysid);
    case MAV_CMD_NAV_RETURN_TO_LAUNCH:
        return selectMavCustomMode(BF_MAV_MODE_RTL, cmd->senderSysid);
    case MAV_CMD_DO_SET_HOME:
        return handleSetHome(cmd);
    case MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN:
        return handleRebootShutdown(param[0]);
#if ENABLE_FLIGHT_PLAN
#if MAVLINK_GROUND_START
    case MAV_CMD_NAV_TAKEOFF:
        return handleNavTakeoff(cmd);
#endif
    case MAV_CMD_NAV_LAND:
        return handleNavLand(cmd);
    case MAV_CMD_DO_REPOSITION:
        return handleReposition(cmd);
    case MAV_CMD_DO_PAUSE_CONTINUE:
        return handlePauseContinue(param[0], cmd->senderSysid);
    case MAV_CMD_MISSION_START:
        return handleMissionStart(param[0], param[1], cmd->senderSysid);
#if ENABLE_TELEMETRY_MAVLINK_MISSION
    case MAV_CMD_DO_SET_MISSION_CURRENT:
        return handleSetMissionCurrent(param[0], param[1]);
#endif
    case MAV_CMD_DO_CHANGE_SPEED:
        return handleChangeSpeed(param[0], param[1], param[2]);
    case MAV_CMD_DO_ORBIT:
        return handleOrbit(cmd);
#endif
#endif
    default:
        return MAV_RESULT_UNSUPPORTED;
    }
}

static void decodeCommandAlt(mavlinkCommand_t *cmd, uint8_t frame, float altM)
{
    if (floatIsNan(altM)) {
        return;
    }
    switch (mavlinkFrameAltToAmslCm(frame, altM, &cmd->altCm)) {
    case MAVLINK_FRAME_ALT_OK:
        cmd->hasAlt = true;
        break;
    case MAVLINK_FRAME_ALT_NO_HOME:
        if (cmd->positionResult == MAV_RESULT_ACCEPTED) {
            cmd->positionResult = MAV_RESULT_TEMPORARILY_REJECTED;
        }
        break;
    case MAVLINK_FRAME_ALT_INVALID:
    case MAVLINK_FRAME_ALT_UNSUPPORTED:
    default:
        cmd->positionResult = MAV_RESULT_DENIED;
        break;
    }
}

static void setCommandLatLon(mavlinkCommand_t *cmd, int32_t lat1e7, int32_t lon1e7)
{
    // Clients that leave the position fields at zero mean no position, not 0,0
    if (lat1e7 == 0 && lon1e7 == 0) {
        return;
    }
    if (lat1e7 < -900000000 || lat1e7 > 900000000 || lon1e7 < -1800000000 || lon1e7 > 1800000000) {
        cmd->positionResult = MAV_RESULT_DENIED;
        return;
    }
    cmd->hasLatLon = true;
    cmd->lat1e7 = lat1e7;
    cmd->lon1e7 = lon1e7;
}

static bool isCommandForUs(uint8_t targetSystem, uint8_t targetComponent)
{
    // Accept broadcast or directed-to-us; ignore commands addressed to other systems.
    return (targetSystem == 0 || targetSystem == MAVLINK_SYSTEM_ID) &&
        (targetComponent == 0 || targetComponent == MAVLINK_COMPONENT_ID);
}

static void mavlinkAckCommand(uint16_t command, uint8_t result, const mavlink_message_t *msg)
{
    mavlinkTxDropped = false;
    mavlinkSendCommandAck(command, result, msg->sysid, msg->compid);
#if ENABLE_TELEMETRY_MAVLINK_COMMANDS
    if (mavlinkRebootRequested != MAVLINK_REBOOT_NONE && !mavlinkTxDropped) {
        mavlinkRebootPending = mavlinkRebootRequested;
    }
    mavlinkRebootRequested = MAVLINK_REBOOT_NONE;
#endif
}

static void handleCommandInt(const mavlink_message_t *msg)
{
    mavlink_command_int_t in;
    mavlink_msg_command_int_decode(msg, &in);

    if (!isCommandForUs(in.target_system, in.target_component)) {
        return;
    }

    mavlinkCommand_t cmd = {
        .command = in.command,
        .param = { in.param1, in.param2, in.param3, in.param4, 0.0f, 0.0f, in.z },
        .relativeAltFrame = mavlinkFrameIsRelativeAlt(in.frame),
        .positionResult = MAV_RESULT_ACCEPTED,
        .senderSysid = msg->sysid,
    };
    if (!mavlinkFrameIsGlobal(in.frame)) {
        if (in.x != INT32_MAX || !floatIsNan(in.z)) {
            cmd.positionResult = MAV_RESULT_DENIED;
        }
    } else {
        if (in.x != INT32_MAX && in.y != INT32_MAX) {
            setCommandLatLon(&cmd, in.x, in.y);
        }
        decodeCommandAlt(&cmd, in.frame, in.z);
    }
    const uint8_t result = mavlinkExecCommand(&cmd);
    mavlinkAckCommand(in.command, result, msg);
}

static void handleCommandLong(const mavlink_message_t *msg)
{
    mavlink_command_long_t in;
    mavlink_msg_command_long_decode(msg, &in);

    if (!isCommandForUs(in.target_system, in.target_component)) {
        return;
    }

    mavlinkCommand_t cmd = {
        .command = in.command,
        .param = { in.param1, in.param2, in.param3, in.param4, in.param5, in.param6, in.param7 },
        .positionResult = MAV_RESULT_ACCEPTED,
        .senderSysid = msg->sysid,
    };
    // COMMAND_LONG carries a position in degrees and metres AMSL; COMMAND_INT keeps full precision
    if (!floatIsNan(in.param5) || !floatIsNan(in.param6)) {
        if (!floatIsFinite(in.param5) || !floatIsFinite(in.param6) || fabsf(in.param5) > 90.0f || fabsf(in.param6) > 180.0f) {
            cmd.positionResult = MAV_RESULT_DENIED;
        } else {
            setCommandLatLon(&cmd, (int32_t)lround((double)in.param5 * 1e7), (int32_t)lround((double)in.param6 * 1e7));
        }
    }
    decodeCommandAlt(&cmd, MAV_FRAME_GLOBAL, in.param7);
    const uint8_t result = mavlinkExecCommand(&cmd);
    mavlinkAckCommand(in.command, result, msg);
}

static void radioStatusReceived(uint8_t txbuf)
{
    radioTxbufFree = txbuf;
    radioStatusMs = millis();
    radioStatusSeq++;
    DEBUG_SET(DEBUG_MAVLINK_TELEMETRY, 1, txbuf);  //!< TX Buffer Free [unit:%]
}

void mavlinkRxPortRadioStatus(uint8_t txbuf)
{
    if (!mavlinkPortOwned) {
        radioStatusReceived(txbuf);
    }
}

// Only this task writes the freshness state; the RX ISR just counts reports, so none is lost.
// An expired report stays expired, so a long silence can't wrap back to fresh.
static bool radioStatusIsFresh(timeMs_t nowMs)
{
    const uint8_t seq = radioStatusSeq;
    if (seq != radioStatusSeenSeq) {
        radioStatusSeenSeq = seq;
        radioStatusFresh = true;
    }
    if (radioStatusFresh && cmpTimeMs(nowMs, radioStatusMs) >= MAVLINK_RADIO_STATUS_TIMEOUT_MS) {
        radioStatusFresh = false;
    }
    return radioStatusFresh;
}

static void mavlinkDispatch(const mavlink_message_t *msg, timeMs_t rxTimeMs)
{
    switch (msg->msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT:
        handleHeartbeatRx(msg, rxTimeMs);
        break;
    case MAVLINK_MSG_ID_RADIO_STATUS:
        radioStatusReceived(mavlink_msg_radio_status_get_txbuf(msg));
        break;
#ifdef USE_SERIALRX_MAVLINK
    case MAVLINK_MSG_ID_MANUAL_CONTROL:
        mavlinkRxHandleManualControl(msg);
        break;
#endif
    case MAVLINK_MSG_ID_PING:
        handlePing(msg);
        break;
    case MAVLINK_MSG_ID_TIMESYNC:
        handleTimesync(msg);
        break;
    case MAVLINK_MSG_ID_COMMAND_LONG:
        handleCommandLong(msg);
        break;
    case MAVLINK_MSG_ID_COMMAND_INT:
        handleCommandInt(msg);
        break;
    default:
#if ENABLE_TELEMETRY_MAVLINK_PARAM
        if (mavParamHandleMessage(msg)) {
            break;
        }
#endif
#if ENABLE_TELEMETRY_MAVLINK_MISSION
        mavMissionHandleMessage(msg);
#endif
        break;
    }
}

static void mavlinkProcessIncoming(void)
{
    if (!mavlinkPortOwned || !mavlinkPort) {
        return;
    }
    // Bound the drain so a flooded link cannot starve the telemetry task.
    uint16_t rxBudget = 64;
    uint32_t rxBytesWaiting = serialRxBytesWaiting(mavlinkPort);
    while (rxBudget-- && rxBytesWaiting-- > 0) {
        const uint8_t c = serialRead(mavlinkPort);
        if (mavlink_parse_char(MAVLINK_COMM_1, c, &mavRxMsg, &mavRxStatus) == MAVLINK_FRAMING_OK) {
            mavlinkDispatch(&mavRxMsg, millis());
        }
    }
}

#if ENABLE_TELEMETRY_MAVLINK_COMMANDS
// Execute a pending reboot only after the COMMAND_ACK has been flushed, so the
// GCS sees the acknowledgement before the link drops.
static void mavlinkRebootIfPending(void)
{
    const mavlinkReboot_e reboot = mavlinkRebootPending;
    if (reboot == MAVLINK_REBOOT_NONE) {
        return;
    }
    mavlinkRebootPending = MAVLINK_REBOOT_NONE;
    if (ARMING_FLAG(ARMED)) {
        mavlinkSendStatusText(MAV_SEVERITY_WARNING, "Reboot cancelled: armed");
        return;
    }
    waitForSerialPortToFinishTransmitting(mavlinkPort);
#if ENABLE_TELEMETRY_MAVLINK_MISSION
    mavMissionSaveIfDisarmed();
#endif
    motorShutdown();
    if (reboot == MAVLINK_REBOOT_BOOTLOADER) {
        systemResetToBootloader(BOOTLOADER_REQUEST_ROM);
    } else {
        systemReset();
    }
}
#endif

#ifdef USE_SERIALRX_MAVLINK
static void mavlinkProcessQueueMessages(void)
{
    uint8_t rxBudget = MAVLINK_RX_QUEUE_SIZE;
    timeMs_t rxTimeMs;
    while (rxBudget-- && mavlinkGetNextQueueMessage(&mavRxMsg, &rxTimeMs)) {
        if (!mavlinkPortOwned) {
            mavlinkDispatch(&mavRxMsg, rxTimeMs);
        }
    }
}
#endif

static void mavlinkLinkUp(void)
{
    // Reset STATUSTEXT de-dup so the first run after link-up emits any current disable reasons.
    lastArmingDisableFlags = 0;
    radioStatusSeenSeq = radioStatusSeq;
    radioStatusFresh = false;
    mavlinkTelemetryEnabled = true;
#if ENABLE_TELEMETRY_MAVLINK_MISSION
    mavMissionInit();
#endif
#if ENABLE_TELEMETRY_MAVLINK_PARAM
    mavParamInit();
#endif
}

void freeMAVLinkTelemetryPort(void)
{
#if MAVLINK_GROUND_START
    missionRequest.active = false;
    if (pendingStart.kind != GROUND_START_NONE) {
        abortGroundStart("aborted", "link closed");
    }
#endif
    closeSerialPort(mavlinkPort);
    mavlinkPort = NULL;
    mavlinkPortOwned = false;
    mavlinkTelemetryEnabled = false;
}

void initMAVLinkTelemetry(void)
{
    gcsSysid = 0;
#if ENABLE_FLIGHT_PLAN
    guidedHold = false;
#endif
#if MAVLINK_GROUND_START
    cancelPendingStart();
    missionRequest.active = false;
#endif
    telemetryPort = telemetryProviderPort(TELEMETRY_PROTOCOL_MAVLINK);
    mavlinkPortSharing = determinePortSharing(telemetryPort, FUNCTION_TELEMETRY_MAVLINK);
}

void configureMAVLinkTelemetryPort(void)
{
    if (telemetryPort == SERIAL_PORT_NONE) {
        return;
    }

    baudRate_e baudRateIndex = telemetryProviderBaud(TELEMETRY_PROTOCOL_MAVLINK, telemetryPort);
    if (baudRateIndex == BAUD_AUTO) {
        // default rate for minimOSD
        baudRateIndex = BAUD_57600;
    }

    mavlinkPort = openSerialPort(telemetryPort, FUNCTION_TELEMETRY_MAVLINK, NULL, NULL, baudRates[baudRateIndex], TELEMETRY_MAVLINK_INITIAL_PORT_MODE, telemetryConfig()->telemetry_inverted ? SERIAL_INVERTED : SERIAL_NOT_INVERTED);

    if (!mavlinkPort) {
        return;
    }

    mavlinkPortOwned = true;
    mavlink_reset_channel_status(MAVLINK_COMM_1);
    mavlinkLinkUp();
}

static void mavlinkSendSystemStatus(void)
{
    uint16_t msgLength;

    const armingDisableFlags_e disableFlags = getArmingDisableFlags();
    const uint32_t customMode = mavlinkComputeCustomMode();
    const bool navigating = FLIGHT_MODE(AUTOPILOT_MODE | GPS_RESCUE_MODE) || flightPlanNavIsRescuePlanActive();
    const bool holdingAltitude = navigating || FLIGHT_MODE(ALT_HOLD_MODE | POS_HOLD_MODE);
    const bool holdingPosition = navigating || FLIGHT_MODE(POS_HOLD_MODE);

    uint32_t present = MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL |
        MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS | MAV_SYS_STATUS_SENSOR_RC_RECEIVER | MAV_SYS_STATUS_PREARM_CHECK;
    if (sensors(SENSOR_ACC)) {
        present |= MAV_SYS_STATUS_SENSOR_3D_ACCEL | MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION;
    }
    if (sensors(SENSOR_MAG)) {
        present |= MAV_SYS_STATUS_SENSOR_3D_MAG | MAV_SYS_STATUS_SENSOR_YAW_POSITION;
    }
    if (sensors(SENSOR_BARO)) {
        present |= MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE | MAV_SYS_STATUS_SENSOR_Z_ALTITUDE_CONTROL;
    }
#ifdef USE_GPS
    if (featureIsEnabled(FEATURE_GPS)) {
        present |= MAV_SYS_STATUS_SENSOR_GPS | MAV_SYS_STATUS_SENSOR_Z_ALTITUDE_CONTROL | MAV_SYS_STATUS_SENSOR_XY_POSITION_CONTROL;
    }
#endif
    if (isBatteryVoltageConfigured()) {
        present |= MAV_SYS_STATUS_SENSOR_BATTERY;
    }

    const uint32_t modeDependent = MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION | MAV_SYS_STATUS_SENSOR_YAW_POSITION |
        MAV_SYS_STATUS_SENSOR_Z_ALTITUDE_CONTROL | MAV_SYS_STATUS_SENSOR_XY_POSITION_CONTROL | MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS;
    uint32_t enabled = present & ~modeDependent;
    if (customMode != BF_MAV_MODE_ACRO) {
        enabled |= present & MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION;
    }
    if (navigating) {
        enabled |= present & MAV_SYS_STATUS_SENSOR_YAW_POSITION;
    }
    if (holdingAltitude) {
        enabled |= present & MAV_SYS_STATUS_SENSOR_Z_ALTITUDE_CONTROL;
    }
    if (holdingPosition) {
        enabled |= present & MAV_SYS_STATUS_SENSOR_XY_POSITION_CONTROL;
    }
    if (ARMING_FLAG(ARMED)) {
        enabled |= MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS;
    }

    uint32_t unhealthy = 0;
    if (disableFlags & ARMING_DISABLED_NO_GYRO) {
        unhealthy |= MAV_SYS_STATUS_SENSOR_3D_GYRO;
    }
    if (disableFlags & ARMING_DISABLED_ACC_CALIBRATION) {
        unhealthy |= MAV_SYS_STATUS_SENSOR_3D_ACCEL;
    }
#ifdef USE_GPS
    if (!gpsIsHealthy()) {
        unhealthy |= MAV_SYS_STATUS_SENSOR_GPS;
    }
#endif
    if (!isRxReceivingSignal()) {
        unhealthy |= MAV_SYS_STATUS_SENSOR_RC_RECEIVER;
    }
    if (getBatteryState() > BATTERY_WARNING) {
        unhealthy |= MAV_SYS_STATUS_SENSOR_BATTERY;
    }
    if (disableFlags & ARMING_DISABLED_MOTOR_PROTOCOL) {
        unhealthy |= MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS;
    }
    if (!ARMING_FLAG(ARMED) && disableFlags) {
        unhealthy |= MAV_SYS_STATUS_PREARM_CHECK;
    }

    uint16_t batteryVoltage = 0;
    int16_t batteryAmperage = -1;
    int8_t batteryRemaining = 100;

    if (getBatteryState() < BATTERY_NOT_PRESENT) {
        batteryVoltage = isBatteryVoltageConfigured() ? getBatteryVoltage() * 10 : batteryVoltage;
        batteryAmperage = isAmperageConfigured() ? getAmperage() : batteryAmperage;
        batteryRemaining = isBatteryVoltageConfigured() ? calculateBatteryPercentageRemaining() : batteryRemaining;
    }

    mavlink_msg_sys_status_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        // onboard_control_sensors_present Bitmask showing which onboard controllers and sensors are present.
        //Value of 0: not present. Value of 1: present. Indices: 0: 3D gyro, 1: 3D acc, 2: 3D mag, 3: absolute pressure,
        // 4: differential pressure, 5: GPS, 6: optical flow, 7: computer vision position, 8: laser based position,
        // 9: external ground-truth (Vicon or Leica). Controllers: 10: 3D angular rate control 11: attitude stabilization,
        // 12: yaw position, 13: z/altitude control, 14: x/y position control, 15: motor outputs / control
        present,
        // onboard_control_sensors_enabled Bitmask showing which onboard controllers and sensors are enabled
        enabled,
        // onboard_control_sensors_health Bitmask showing which onboard controllers and sensors are operational or have an error.
        present & ~unhealthy,
        // load Maximum usage in percent of the mainloop time, (0%: 0, 100%: 1000) should be always below 1000
        getAverageSystemLoadPercent() * 10,
        // voltage_battery Battery voltage, in millivolts (1 = 1 millivolt)
        batteryVoltage,
        // current_battery Battery current, in 10*milliamperes (1 = 10 milliampere), -1: autopilot does not measure the current
        batteryAmperage,
        // battery_remaining Remaining battery energy: (0%: 0, 100%: 100), -1: autopilot estimate the remaining battery
        batteryRemaining,
        // drop_rate_comm Communication drops in percent, (0%: 0, 100%: 10'000), (UART, I2C, SPI, CAN), dropped packets on all links (packets that were corrupted on reception on the MAV)
        0,
        // errors_comm Communication errors (UART, I2C, SPI, CAN), dropped packets on all links (packets that were corrupted on reception on the MAV)
        0,
        // errors_count1 Autopilot-specific errors
        0,
        // errors_count2 Autopilot-specific errors
        0,
        // errors_count3 Autopilot-specific errors
        0,
        // errors_count4 Autopilot-specific errors
        0,
        // extended parameters, set to zero
        0,
        0,
        0);
    msgLength = mavlink_msg_to_send_buffer(mavBuffer, &mavMsg);
    mavlinkSerialWrite(mavBuffer, msgLength);

    // Packets transmit counter to debug actual data rate
    static uint32_t transmitCounter = 0;
    DEBUG_SET(DEBUG_MAVLINK_TELEMETRY, 2, transmitCounter);  //!< System Status TX Count
    transmitCounter = (transmitCounter + 1) % 100;
}

static void mavlinkSendRCChannelsAndRSSI(void)
{
    uint16_t msgLength;
    mavlink_msg_rc_channels_raw_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        // time_boot_ms Timestamp (milliseconds since system boot)
        millis(),
        // port Servo output port (set of 8 outputs = 1 port). Most MAVs will just use one, but this allows to encode more than 8 servos.
        0,
        // chan1_raw RC channel 1 value, in microseconds
        (rxRuntimeState.channelCount >= 1) ? rcNormToUs(rcGetChannel(0)) : 0,
        // chan2_raw RC channel 2 value, in microseconds
        (rxRuntimeState.channelCount >= 2) ? rcNormToUs(rcGetChannel(1)) : 0,
        // chan3_raw RC channel 3 value, in microseconds
        (rxRuntimeState.channelCount >= 3) ? rcNormToUs(rcGetChannel(2)) : 0,
        // chan4_raw RC channel 4 value, in microseconds
        (rxRuntimeState.channelCount >= 4) ? rcNormToUs(rcGetChannel(3)) : 0,
        // chan5_raw RC channel 5 value, in microseconds
        (rxRuntimeState.channelCount >= 5) ? rcNormToUs(rcGetChannel(4)) : 0,
        // chan6_raw RC channel 6 value, in microseconds
        (rxRuntimeState.channelCount >= 6) ? rcNormToUs(rcGetChannel(5)) : 0,
        // chan7_raw RC channel 7 value, in microseconds
        (rxRuntimeState.channelCount >= 7) ? rcNormToUs(rcGetChannel(6)) : 0,
        // chan8_raw RC channel 8 value, in microseconds
        (rxRuntimeState.channelCount >= 8) ? rcNormToUs(rcGetChannel(7)) : 0,
        // rssi Receive signal strength indicator, 0: 0%, 254: 100%
        scaleRange(getRssi(), 0, RSSI_MAX_VALUE, 0, 254));
    msgLength = mavlink_msg_to_send_buffer(mavBuffer, &mavMsg);
    mavlinkSerialWrite(mavBuffer, msgLength);

    // Packets transmit counter to debug actual data rate
    static uint32_t transmitCounter = 0;
    DEBUG_SET(DEBUG_MAVLINK_TELEMETRY, 3, transmitCounter);  //!< RC Channels TX Count
    transmitCounter = (transmitCounter + 1) % 100;
}

#if defined(USE_GPS)
static void mavlinkSendGpsRaw(void)
{
    uint16_t msgLength;

    if (!sensors(SENSOR_GPS)) {
        return;
    }

    const uint8_t gpsFixType = STATE(GPS_FIX) ? GPS_FIX_TYPE_3D_FIX : GPS_FIX_TYPE_NO_FIX;

    mavlink_msg_gps_raw_int_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        // time_usec Timestamp (microseconds since UNIX epoch or microseconds since system boot)
        micros(),
        // fix_type 0-1: no fix, 2: 2D fix, 3: 3D fix. Some applications will not use the value of this field unless it is at least two, so always correctly fill in the fix.
        gpsFixType,
        // lat Latitude in 1E7 degrees
        gpsSol.llh.lat,
        // lon Longitude in 1E7 degrees
        gpsSol.llh.lon,
        // alt Altitude in 1E3 meters (millimeters) above MSL
        gpsSol.llh.altCm * 10,
        // eph GPS HDOP horizontal dilution of position (unitless * 100). If unknown, set to: UINT16_MAX
        gpsSol.dop.hdop,
        // epv GPS VDOP vertical dilution of position (unitless * 100). If unknown, set to: UINT16_MAX
        gpsSol.dop.vdop,
        // vel GPS ground speed (m/s * 100). If unknown, set to: UINT16_MAX
        gpsSol.groundSpeed,
        // cog Course over ground (NOT heading, but direction of movement) in degrees * 100, 0.0..359.99 degrees. If unknown, set to: UINT16_MAX
        gpsSol.groundCourse * 10,
        // satellites_visible Number of satellites visible. If unknown, set to 255
        gpsSol.numSat,
        // Altitude [mm] (above WGS84, EGM96 ellipsoid). Positive for up.
        gpsSol.llh.altCm * 10,
        // h_acc [mm] Position uncertainty
        gpsSol.acc.hAcc,
        // v_acc [mm] Altitude uncertainty
        gpsSol.acc.vAcc,
        // vel_acc [mm/s] Speed uncertainty
        gpsSol.acc.sAcc,
        // [degE5] Heading / track uncertainty - Unused
        UINT32_MAX,
        //Yaw in earth frame from north. Use 0 if this GPS does not provide yaw - Unused
        0);
    msgLength = mavlink_msg_to_send_buffer(mavBuffer, &mavMsg);
    mavlinkSerialWrite(mavBuffer, msgLength);

    // Packets transmit counter to debug actual data rate
    static uint32_t transmitCounter = 0;
    DEBUG_SET(DEBUG_MAVLINK_TELEMETRY, 4, transmitCounter);  //!< GPS Raw TX Count
    transmitCounter = (transmitCounter + 1) % 100;
}

static uint16_t getHeadingCentidegrees(void)
{
    return (uint16_t)(attitude.values.yaw * 10);
}

static void mavlinkSendGpsGlobalPosition(void)
{
    uint16_t msgLength;

    if (!sensors(SENSOR_GPS)) {
        return;
    }

    // Global position
    mavlink_msg_global_position_int_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        // time_usec Timestamp (microseconds since UNIX epoch or microseconds since system boot)
        micros(),
        // lat Latitude in 1E7 degrees
        gpsSol.llh.lat,
        // lon Longitude in 1E7 degrees
        gpsSol.llh.lon,
        // alt Altitude in 1E3 meters (millimeters) above MSL
        gpsSol.llh.altCm * 10,
        // relative_alt Altitude above ground in meters, expressed as * 1000 (millimeters)
        getEstimatedAltitudeCm() * 10,
        // Ground X Speed (Latitude), expressed as m/s * 100
        gpsSol.velned.velN,
        // Ground Y Speed (Longitude), expressed as m/s * 100
        gpsSol.velned.velE,
        // Ground Z Speed (Altitude), expressed as m/s * 100
        gpsSol.velned.velD,
        // hdg Vehicle heading (yaw angle), 0.0..359.99 degrees in centidegrees. UINT16_MAX = unknown.
        getHeadingCentidegrees()
    );
    msgLength = mavlink_msg_to_send_buffer(mavBuffer, &mavMsg);
    mavlinkSerialWrite(mavBuffer, msgLength);
}

static void mavlinkSendGpsGlobalOrigin(void)
{
    uint16_t msgLength;

    if (!STATE(GPS_FIX_HOME)) {
        return;
    }

    mavlink_msg_gps_global_origin_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        // Latitude (WGS84), expressed as * 1E7
        GPS_home_llh.lat,
        // Longitude (WGS84), expressed as * 1E7
        GPS_home_llh.lon,
        // Altitude(WGS84), expressed as * 1000
        GPS_home_llh.altCm * 10,
        // Timestamp
        micros());
    msgLength = mavlink_msg_to_send_buffer(mavBuffer, &mavMsg);
    mavlinkSerialWrite(mavBuffer, msgLength);
}

static void mavlinkSendHomePosition(void)
{
    if (!STATE(GPS_FIX_HOME)) {
        return;
    }

    static const float identityQuat[4] = { 1.0f, 0.0f, 0.0f, 0.0f };
    mavlink_msg_home_position_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        GPS_home_llh.lat,
        GPS_home_llh.lon,
        GPS_home_llh.altCm * 10,
        0.0f, 0.0f, 0.0f,
        identityQuat,
        0.0f, 0.0f, 0.0f,
        micros());
    const uint16_t msgLength = mavlink_msg_to_send_buffer(mavBuffer, &mavMsg);
    mavlinkSerialWrite(mavBuffer, msgLength);
}
#endif

static void mavlinkSendAttitude(void)
{
    uint16_t msgLength;
    mavlink_msg_attitude_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        // time_boot_ms Timestamp (milliseconds since system boot)
        millis(),
        // roll Roll angle (rad)
        DECIDEGREES_TO_RADIANS(attitude.values.roll),
        // pitch Pitch angle (rad)
        DECIDEGREES_TO_RADIANS(-attitude.values.pitch),
        // yaw Yaw angle (rad)
        DECIDEGREES_TO_RADIANS(attitude.values.yaw),
        // rollspeed Roll angular speed (rad/s)
        DEGREES_TO_RADIANS(gyro.gyroADCf[FD_ROLL]),
        // pitchspeed Pitch angular speed (rad/s)
        DEGREES_TO_RADIANS(-gyro.gyroADCf[FD_PITCH]),
        // yawspeed Yaw angular speed (rad/s)
        DEGREES_TO_RADIANS(-gyro.gyroADCf[FD_YAW]));
    msgLength = mavlink_msg_to_send_buffer(mavBuffer, &mavMsg);
    mavlinkSerialWrite(mavBuffer, msgLength);

    // Packets transmit counter to debug actual data rate
    static uint32_t transmitCounter = 0;
    DEBUG_SET(DEBUG_MAVLINK_TELEMETRY, 5, transmitCounter);  //!< Attitude TX Count
    transmitCounter = (transmitCounter + 1) % 100;
}

static void mavlinkSendHeartbeat(void)
{
    uint16_t msgLength;

    uint8_t mavModes = MAV_MODE_FLAG_MANUAL_INPUT_ENABLED | MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
    if (ARMING_FLAG(ARMED)) {
        mavModes |= MAV_MODE_FLAG_SAFETY_ARMED;
    }

    uint8_t mavSystemType;
    switch (mixerConfig()->mixerMode)
    {
        case MIXER_TRI:
            mavSystemType = MAV_TYPE_TRICOPTER;
            break;
        case MIXER_QUADP:
        case MIXER_QUADX:
        case MIXER_Y4:
        case MIXER_VTAIL4:
            mavSystemType = MAV_TYPE_QUADROTOR;
            break;
        case MIXER_Y6:
        case MIXER_HEX6:
        case MIXER_HEX6X:
            mavSystemType = MAV_TYPE_HEXAROTOR;
            break;
        case MIXER_OCTOX8:
        case MIXER_OCTOX8P:
        case MIXER_OCTOFLATP:
        case MIXER_OCTOFLATX:
            mavSystemType = MAV_TYPE_OCTOROTOR;
            break;
        case MIXER_FLYING_WING:
        case MIXER_AIRPLANE:
        case MIXER_CUSTOM_AIRPLANE:
            mavSystemType = MAV_TYPE_FIXED_WING;
            break;
        case MIXER_HELI_120_CCPM:
        case MIXER_HELI_90_DEG:
            mavSystemType = MAV_TYPE_HELICOPTER;
            break;
        default:
            mavSystemType = MAV_TYPE_GENERIC;
            break;
    }

    const uint32_t mavCustomMode = mavlinkComputeCustomMode();
    if (mavCustomMode != BF_MAV_MODE_ACRO) {
        mavModes |= MAV_MODE_FLAG_STABILIZE_ENABLED;
    }
    if (mavCustomMode == BF_MAV_MODE_AUTOPILOT || mavCustomMode == BF_MAV_MODE_RTL) {
        mavModes |= MAV_MODE_FLAG_GUIDED_ENABLED | MAV_MODE_FLAG_AUTO_ENABLED;
    } else if (mavCustomMode == BF_MAV_MODE_GUIDED || mavCustomMode == BF_MAV_MODE_TAKEOFF || mavCustomMode == BF_MAV_MODE_LAND || mavCustomMode == BF_MAV_MODE_HOLD) {
        mavModes |= MAV_MODE_FLAG_GUIDED_ENABLED;
    }

    uint8_t mavSystemState = 0;
    if (ARMING_FLAG(ARMED)) {
        if (failsafeIsActive()) {
            mavSystemState = MAV_STATE_CRITICAL;
        }
        else {
            mavSystemState = MAV_STATE_ACTIVE;
        }
    }
    else {
        mavSystemState = MAV_STATE_STANDBY;
    }

    mavlink_msg_heartbeat_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        // type Type of the MAV (quadrotor, helicopter, etc., up to 15 types, defined in MAV_TYPE ENUM)
        mavSystemType,
        // autopilot Autopilot type / class. defined in MAV_AUTOPILOT ENUM
        MAV_AUTOPILOT_BETAFLIGHT,
        // base_mode System mode bitfield, see MAV_MODE_FLAGS ENUM in mavlink/include/mavlink_types.h
        mavModes,
        // custom_mode A bitfield for use for autopilot-specific flags.
        mavCustomMode,
        // system_status System status flag, see MAV_STATE ENUM
        mavSystemState);
    msgLength = mavlink_msg_to_send_buffer(mavBuffer, &mavMsg);
    mavlinkSerialWrite(mavBuffer, msgLength);

    // Packets transmit counter to debug actual data rate
    static uint32_t transmitCounter = 0;
    DEBUG_SET(DEBUG_MAVLINK_TELEMETRY, 6, transmitCounter);  //!< Heartbeat TX Count
    transmitCounter = (transmitCounter + 1) % 100;
}

static uint8_t mavlinkLandedState(void)
{
    if (!ARMING_FLAG(ARMED) || !wasThrottleRaised()) {
        return MAV_LANDED_STATE_ON_GROUND;
    }
#if ENABLE_FLIGHT_PLAN
    if (flightPlanNavIsTakingOff()) {
        return MAV_LANDED_STATE_TAKEOFF;
    }
#endif
    bool landing = failsafePhase() == FAILSAFE_LANDING || flightPlanNavIsRescueDescentActive();
#if ENABLE_FLIGHT_PLAN
    landing = landing || (flightPlanNavIsActive() && flightPlanNavGetState() == FP_NAV_LANDING);
#endif
    return landing ? MAV_LANDED_STATE_LANDING : MAV_LANDED_STATE_IN_AIR;
}

static void mavlinkSendExtendedSysState(void)
{
    mavlink_msg_extended_sys_state_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        MAV_VTOL_STATE_UNDEFINED, mavlinkLandedState());
    const uint16_t msgLength = mavlink_msg_to_send_buffer(mavBuffer, &mavMsg);
    mavlinkSerialWrite(mavBuffer, msgLength);
}

static uint16_t mavlinkMotorThrottlePercent(void)
{
    const uint8_t motorCount = getMotorCount();
    if (!ARMING_FLAG(ARMED) || motorCount == 0) {
        return 0;
    }

    const bool reversible = featureIsEnabled(FEATURE_3D);
    const float stopped = getMotorOutputDisarmed();
    float sum = 0.0f;
    for (int i = 0; i < motorCount; i++) {
        if (motor[i] == stopped) {
            continue;
        }
        const float external = motorConvertToExternal(motor[i]);
        const float drive = reversible
            ? fabsf(external - PWM_RANGE_MIDDLE) / (PWM_RANGE / 2)
            : (external - PWM_RANGE_MIN) / PWM_RANGE;
        sum += constrainf(drive, 0.0f, 1.0f);
    }
    return lrintf(sum * 100.0f / motorCount);
}

static void mavlinkSendHUD(void)
{
    uint16_t msgLength;
    float mavAltitude = 0;
    float mavGroundSpeed = 0;
    float mavAirSpeed = 0;

#if defined(USE_GPS)
    if (sensors(SENSOR_GPS)) {
        mavGroundSpeed = gpsSol.groundSpeed / 100.0f;
        mavAltitude = gpsSol.llh.altCm / 100.0f;
    }
#endif

    mavlink_msg_vfr_hud_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        // airspeed Current airspeed in m/s
        mavAirSpeed,
        // groundspeed Current ground speed in m/s
        mavGroundSpeed,
        // heading Current heading in degrees, in compass units (0..360, 0=north)
        headingOrScaledMilliAmpereHoursDrawn(),
        // throttle Current throttle setting in integer percent, 0 to 100
        mavlinkMotorThrottlePercent(),
        // alt Current altitude (MSL), in meters
        mavAltitude,
        // climb Current climb rate in meters/second
        getAltitudeDerivative() / 100.0f);
    msgLength = mavlink_msg_to_send_buffer(mavBuffer, &mavMsg);
    mavlinkSerialWrite(mavBuffer, msgLength);
}

static void mavlinkSendBatteryStatus(void)
{
    uint16_t msgLength;

    uint16_t voltages[MAVLINK_MSG_BATTERY_STATUS_FIELD_VOLTAGES_LEN];
    uint16_t voltagesExt[MAVLINK_MSG_BATTERY_STATUS_FIELD_VOLTAGES_EXT_LEN];
    memset(voltages, 0xff, sizeof(voltages));
    memset(voltagesExt, 0, sizeof(voltagesExt));
    if (isBatteryVoltageConfigured()) {
        uint8_t batteryCellCount = getBatteryCellCount();
        if (batteryCellCount > 0 && telemetryConfig()->report_cell_voltage) {
            for (int cell=0; cell < batteryCellCount && cell < MAVLINK_MSG_BATTERY_STATUS_FIELD_VOLTAGES_LEN + MAVLINK_MSG_BATTERY_STATUS_FIELD_VOLTAGES_EXT_LEN; cell++) {
                if (cell < MAVLINK_MSG_BATTERY_STATUS_FIELD_VOLTAGES_LEN) {
                    voltages[cell] = getBatteryAverageCellVoltage() * 10;
                } else {
                    voltagesExt[cell - MAVLINK_MSG_BATTERY_STATUS_FIELD_VOLTAGES_LEN] = getBatteryAverageCellVoltage() * 10;
                }
            }
        } else {
            voltages[0] = getBatteryVoltage() * 10;
        }
    }

    // Battery amperage in centiamps (cA), -1 if not available
    int16_t batteryAmperage = -1;
    if (isAmperageConfigured()) {
        batteryAmperage = getAmperage(); // Already in cA (0.01A)
    }

    // mAh consumed, -1 if not available
    int32_t amperageConsumed = -1;
    if (isAmperageConfigured()) {
        amperageConsumed = getMAhDrawn(); // This is the key field for "Capa"
    }

    // Battery percentage remaining
    int8_t batteryRemaining = -1;
    if (isBatteryVoltageConfigured()) {
        batteryRemaining = calculateBatteryPercentageRemaining();
    }

    // Temperature: INT16_MAX if unknown
    int16_t temperature = INT16_MAX;

    mavlink_msg_battery_status_pack(
        MAVLINK_SYSTEM_ID,
        MAVLINK_COMPONENT_ID,
        &mavMsg,
        0,                    // id: Battery ID (0 = main battery)
        0,                    // battery_function: 0 = MAV_BATTERY_FUNCTION_UNKNOWN
        0,                    // type: 0 = MAV_BATTERY_TYPE_UNKNOWN (could use MAV_BATTERY_TYPE_LIPO = 1)
        temperature,          // temperature: INT16_MAX = unknown
        voltages,             // voltages[10]: Cell voltages in mV
        batteryAmperage,      // current_battery: Current in cA
        amperageConsumed,     // current_consumed: mAh drawn (CRITICAL for "Capa")
        -1,                   // energy_consumed: -1 = not available (could calculate from Wh if needed)
        batteryRemaining,     // battery_remaining: Percentage 0-100
        0,                    // time_remaining: 0 = not calculated
        MAV_BATTERY_CHARGE_STATE_UNDEFINED, // charge_state: 0 = MAV_BATTERY_CHARGE_STATE_UNDEFINED
        voltagesExt,          // voltages_ext[4]: Cells 11-14, not used
        0,                    // mode: 0 = normal
        0                     // fault_bitmask: 0 = no faults
    );

    msgLength = mavlink_msg_to_send_buffer(mavBuffer, &mavMsg);
    mavlinkSerialWrite(mavBuffer, msgLength);

    // Packets transmit counter to debug actual data rate
    static uint32_t transmitCounter = 0;
    DEBUG_SET(DEBUG_MAVLINK_TELEMETRY, 7, transmitCounter);  //!< Battery Status TX Count
    transmitCounter = (transmitCounter + 1) % 100;
}

/* MAVLink telemetry output data messages
* updateInterval values are UINT32_MAX-initialized and populated from CLI settings via configureMAVLinkOutputMessagesIntervals()
* The CLI commands set rates for the messages streams groups
* The MAV_CMD_SET_MESSAGE_INTERVAL handler will set the update time for any message individually by message id from the GCS command
*/
static mavlinkTelemetryOutputMessage_t mavTelemetryOutputMessages[] = {
    {
        .id = MAVLINK_MSG_ID_SYS_STATUS,
        .stream = MAV_DATA_STREAM_EXTENDED_STATUS,
        .updateInterval = UINT32_MAX,
        .updateTime = 0,
        .sendMessageFunc = mavlinkSendSystemStatus,
    },
    {
        .id = MAVLINK_MSG_ID_SYSTEM_TIME,
        .stream = MAV_DATA_STREAM_EXTENDED_STATUS,
        .updateInterval = UINT32_MAX,
        .updateTime = 0,
        .sendMessageFunc = mavlinkSendSystemTime,
    },
    {
        .id = MAVLINK_MSG_ID_EXTENDED_SYS_STATE,
        .stream = MAV_DATA_STREAM_EXTENDED_STATUS,
        .updateInterval = UINT32_MAX,
        .updateTime = 0,
        .sendMessageFunc = mavlinkSendExtendedSysState,
    },
    {
        .id = MAVLINK_MSG_ID_RC_CHANNELS_RAW,
        .stream = MAV_DATA_STREAM_RC_CHANNELS,
        .updateInterval = UINT32_MAX,
        .updateTime = 0,
        .sendMessageFunc = mavlinkSendRCChannelsAndRSSI,
    },
#ifdef USE_GPS
    {
        .id = MAVLINK_MSG_ID_GPS_RAW_INT,
        .stream = MAV_DATA_STREAM_POSITION,
        .updateInterval = UINT32_MAX,
        .updateTime = 0,
        .sendMessageFunc = mavlinkSendGpsRaw,
    },
    {
        .id = MAVLINK_MSG_ID_GLOBAL_POSITION_INT,
        .stream = MAV_DATA_STREAM_POSITION,
        .updateInterval = UINT32_MAX,
        .updateTime = 0,
        .sendMessageFunc = mavlinkSendGpsGlobalPosition,
    },
    {
        .id = MAVLINK_MSG_ID_GPS_GLOBAL_ORIGIN,
        .defaultInterval = 5000,
        .updateInterval = UINT32_MAX,
        .updateTime = 0,
        .sendMessageFunc = mavlinkSendGpsGlobalOrigin,
    },
    {
        .id = MAVLINK_MSG_ID_HOME_POSITION,
        .defaultInterval = 5000,
        .updateInterval = UINT32_MAX,
        .updateTime = 0,
        .sendMessageFunc = mavlinkSendHomePosition,
    },
#endif
    {
        .id = MAVLINK_MSG_ID_ATTITUDE,
        .stream = MAV_DATA_STREAM_EXTRA1,
        .updateInterval = UINT32_MAX,
        .updateTime = 0,
        .sendMessageFunc = mavlinkSendAttitude,
    },
    {
        .id = MAVLINK_MSG_ID_HEARTBEAT,
        .fixedInterval = 1000,
        .updateInterval = UINT32_MAX,
        .updateTime = 0,
        .sendMessageFunc = mavlinkSendHeartbeat,
    },
    {
        .id = MAVLINK_MSG_ID_VFR_HUD,
        .stream = MAV_DATA_STREAM_EXTRA2,
        .updateInterval = UINT32_MAX,
        .updateTime = 0,
        .sendMessageFunc = mavlinkSendHUD,
    },
    {
        .id = MAVLINK_MSG_ID_BATTERY_STATUS,
        .stream = MAV_DATA_STREAM_EXTRA3,
        .updateInterval = UINT32_MAX,
        .updateTime = 0,
        .sendMessageFunc = mavlinkSendBatteryStatus,
    },
#if ENABLE_TELEMETRY_MAVLINK_MISSION
    {
        .id = MAVLINK_MSG_ID_MISSION_CURRENT,
        .fixedInterval = 1000,
        .updateInterval = UINT32_MAX,
        .updateTime = 0,
        .sendMessageFunc = mavMissionSendCurrent,
    },
#endif
};
#define TELEMETRIES_OUTPUT_MESSAGES_COUNT ARRAYLEN(mavTelemetryOutputMessages)

static uint32_t getDefaultUpdateInterval(const mavlinkTelemetryOutputMessage_t *msg)
{
    if (msg->fixedInterval) {
        return msg->fixedInterval;
    }
    if (msg->defaultInterval) {
        return msg->defaultInterval;
    }

    uint32_t rate = 0;
    uint32_t updateInterval;

    switch (msg->stream) {
    case MAV_DATA_STREAM_EXTENDED_STATUS:
        rate = telemetryConfig()->mavlink_extended_status_rate;
        break;
    case MAV_DATA_STREAM_RC_CHANNELS:
        rate = telemetryConfig()->mavlink_rc_channels_rate;
        break;
    case MAV_DATA_STREAM_EXTRA1:
        rate = telemetryConfig()->mavlink_extra1_rate;
        break;
    case MAV_DATA_STREAM_EXTRA2:
        rate = telemetryConfig()->mavlink_extra2_rate;
        break;
    case MAV_DATA_STREAM_EXTRA3:
        rate = telemetryConfig()->mavlink_extra3_rate;
        break;
    case MAV_DATA_STREAM_POSITION:
        rate = telemetryConfig()->mavlink_position_rate;
        break;
    }

    if (rate != 0) {
        updateInterval = 1000 / rate;
        if (updateInterval < MIN_MAVLINK_TELEMETRY_UPDATE_INTERVAL_MS) {
            updateInterval = MIN_MAVLINK_TELEMETRY_UPDATE_INTERVAL_MS;
        }
    } else {
        updateInterval = UINT32_MAX;
    }

    return updateInterval;
}

static void configureMAVLinkOutputMessagesIntervals(void)
{
    // Seed timers to avoid burst on enable
    timeMs_t nowMs = millis();

    for (uint16_t i = 0; i < TELEMETRIES_OUTPUT_MESSAGES_COUNT; i++) {
        mavTelemetryOutputMessages[i].updateInterval = getDefaultUpdateInterval(&mavTelemetryOutputMessages[i]);
        mavTelemetryOutputMessages[i].intervalSet = false;
        // Phase offset (3*i) staggers transmissions across ~15ms to reduce TX buffer spikes
        if (mavTelemetryOutputMessages[i].updateInterval != UINT32_MAX) {
            mavTelemetryOutputMessages[i].updateTime =  nowMs + mavTelemetryOutputMessages[i].updateInterval + 3 * i;
        }
    }
}

static void setUpdateInterval(mavlinkTelemetryOutputMessage_t *msg, uint32_t intervalMs, timeMs_t nowMs)
{
    msg->updateInterval = intervalMs;
    if (intervalMs != UINT32_MAX && cmpTimeMs(msg->updateTime, nowMs + intervalMs) > 0) {
        msg->updateTime = nowMs + intervalMs;
    }
}

// A rate the GCS set with SET_MESSAGE_INTERVAL stays until it asks for the default again
void mavlinkStreamRatesChanged(void)
{
    const timeMs_t nowMs = millis();
    for (uint16_t i = 0; i < TELEMETRIES_OUTPUT_MESSAGES_COUNT; i++) {
        mavlinkTelemetryOutputMessage_t *msg = &mavTelemetryOutputMessages[i];
        if (msg->intervalSet) {
            continue;
        }
        setUpdateInterval(msg, getDefaultUpdateInterval(msg), nowMs);
    }
}

bool mavlinkTxHasRoom(uint16_t bytes)
{
    return mavlinkPort && serialTxBytesFree(mavlinkPort) >= bytes + mavlinkTxReserve;
}

static bool mavlinkSendStreamMessage(uint32_t messageId)
{
    for (uint16_t i = 0; i < TELEMETRIES_OUTPUT_MESSAGES_COUNT; i++) {
        if (mavTelemetryOutputMessages[i].id == messageId) {
            mavTelemetryOutputMessages[i].sendMessageFunc();
            return true;
        }
    }
    return false;
}

// A return value of -1 indicates this stream is disabled, 0 indicates it is not available, > 0 indicates the interval at which it is sent.
static int32_t getMessageUpdateInterval(uint32_t messageId)
{
    int32_t updateIntervalUs = 0;
    for (uint16_t i = 0; i < TELEMETRIES_OUTPUT_MESSAGES_COUNT; i++) {
        if (mavTelemetryOutputMessages[i].id == messageId) {
            uint32_t updateIntervalMs = mavTelemetryOutputMessages[i].updateInterval;
            if (updateIntervalMs == UINT32_MAX) {
                updateIntervalUs = -1;
            } else {
                updateIntervalUs = updateIntervalMs * 1000 <= INT32_MAX ? (int32_t)(updateIntervalMs * 1000) : INT32_MAX;
            }
            break;
        }
    }
    return updateIntervalUs;
}

// Set intervalMs update interval for MAVLink message
// If intervalMs == 0, then set default value from config
// If intervalMs == UINT32_MAX, then switch off message send
static bool setMessageUpdateInterval(uint32_t messageId, uint32_t intervalMs)
{
    for (uint16_t i = 0; i < TELEMETRIES_OUTPUT_MESSAGES_COUNT; i++) {
        mavlinkTelemetryOutputMessage_t *msg = &mavTelemetryOutputMessages[i];
        if (msg->id == messageId) {
            if (msg->fixedInterval && intervalMs != 0) {
                return false;
            }
            msg->intervalSet = intervalMs != 0;
            if (intervalMs == 0) { // Set default value
                intervalMs = getDefaultUpdateInterval(msg);
            }
            if (intervalMs < MIN_MAVLINK_TELEMETRY_UPDATE_INTERVAL_MS) {
                intervalMs = MIN_MAVLINK_TELEMETRY_UPDATE_INTERVAL_MS;
            }
            setUpdateInterval(msg, intervalMs, millis());
            return true;
        }
    }
    return false;
}

static bool streamMessageIsDue(const mavlinkTelemetryOutputMessage_t *msg, timeMs_t nowMs)
{
    return msg->updateInterval != UINT32_MAX && msg->sendMessageFunc != NULL && cmpTimeMs(nowMs, msg->updateTime) >= 0;
}

static void sendStreamMessage(mavlinkTelemetryOutputMessage_t *msg, timeMs_t nowMs)
{
    mavlinkTxDropped = false;
    msg->sendMessageFunc();
    if (mavlinkTxDropped) {
        msg->updateTime = nowMs;
    } else {
        msg->updateTime = nowMs + msg->updateInterval;
    }
}

static mavlinkTelemetryOutputMessage_t *mostOverdueStreamMessage(timeMs_t nowMs)
{
    mavlinkTelemetryOutputMessage_t *next = NULL;
    for (uint16_t i = 0; i < TELEMETRIES_OUTPUT_MESSAGES_COUNT; i++) {
        mavlinkTelemetryOutputMessage_t *msg = &mavTelemetryOutputMessages[i];
        if (!streamMessageIsDue(msg, nowMs)) {
            continue;
        }
        if (msg->id == MAVLINK_MSG_ID_HEARTBEAT) {
            return msg;
        }
        if (!next || cmpTimeMs(next->updateTime, msg->updateTime) > 0) {
            next = msg;
        }
    }
    return next;
}

// A radio that reports its buffer gets one stream frame per pass, so it sees each frame land before the next
static void processMAVLinkTelemetry(bool oneStreamFrame)
{
    const timeMs_t nowMs = millis();
    if (oneStreamFrame) {
        mavlinkTelemetryOutputMessage_t *msg = mostOverdueStreamMessage(nowMs);
        if (msg) {
            sendStreamMessage(msg, nowMs);
        }
    } else {
        for (uint16_t i = 0; i < TELEMETRIES_OUTPUT_MESSAGES_COUNT; i++) {
            if (streamMessageIsDue(&mavTelemetryOutputMessages[i], nowMs)) {
                sendStreamMessage(&mavTelemetryOutputMessages[i], nowMs);
            }
        }
    }

    if (nextAvailableModeIndex && mavlinkTxHasRoom(MAVLINK_NUM_NON_PAYLOAD_BYTES + MAVLINK_MSG_ID_AVAILABLE_MODES_LEN)) {
        mavlinkSendAvailableMode(nextAvailableModeIndex);
        nextAvailableModeIndex = (nextAvailableModeIndex < BF_MAV_MODE_COUNT) ? nextAvailableModeIndex + 1 : 0;
    }
#if ENABLE_TELEMETRY_MAVLINK_PARAM
    mavParamSendNext();
#endif
}

// A MAVLink receiver link is bidirectional, so telemetry rides on the RX port
// without a provider slot, as CRSF does; a configured provider still wins.
static bool mavlinkTelemetryOnRxPort(void)
{
#ifdef USE_SERIALRX_MAVLINK
    if (telemetryPort == SERIAL_PORT_NONE && rxRuntimeState.serialrxProvider == SERIALRX_MAVLINK) {
        return true;
    }
#endif
    return telemetryPort != SERIAL_PORT_NONE && telemetryCheckRxPortShared(telemetryPort, rxRuntimeState.serialrxProvider);
}

void checkMAVLinkTelemetryState(void)
{
    if (mavlinkTelemetryOnRxPort()) {
        if (!mavlinkTelemetryEnabled && telemetrySharedPort != NULL) {
            mavlinkPort = telemetrySharedPort;
            mavlinkPortOwned = false;
            mavlinkLinkUp();
            configureMAVLinkOutputMessagesIntervals();
        }
    } else {
        bool newTelemetryEnabledValue = telemetryDetermineEnabledState(mavlinkPortSharing);

        if (newTelemetryEnabledValue == mavlinkTelemetryEnabled) {
            return;
        }

        if (newTelemetryEnabledValue) {
            configureMAVLinkTelemetryPort();
            configureMAVLinkOutputMessagesIntervals();
        } else {
            freeMAVLinkTelemetryPort();
        }
    }
}

void handleMAVLinkTelemetry(void)
{
#if ENABLE_TELEMETRY_MAVLINK_MISSION
    mavMissionSaveIfDisarmed();
#endif

    if (!mavlinkTelemetryEnabled || !mavlinkPort) {
        return;
    }

#ifdef USE_SERIALRX_MAVLINK
    mavlinkProcessQueueMessages();
#endif
    mavlinkProcessIncoming();
#if ENABLE_TELEMETRY_MAVLINK_COMMANDS
    mavlinkRebootIfPending();
#endif
#if MAVLINK_GROUND_START
    updatePendingStart(millis());
    updateMissionRequest(millis());
#endif
#if ENABLE_TELEMETRY_MAVLINK_MISSION
    mavMissionUpdate(millis());
#endif

    bool shouldSendTelemetry = false;
    uint32_t now = micros();
    const bool radioReporting = radioStatusIsFresh(millis());
    if (radioReporting) {
        shouldSendTelemetry = radioTxbufFree > telemetryConfig()->mavlink_min_txbuff;
        DEBUG_SET(DEBUG_MAVLINK_TELEMETRY, 0, shouldSendTelemetry ? 1 : 0);  //!< Telemetry Due
    } else if ((now - lastMavlinkMessageTime) >= TELEMETRY_MAVLINK_DELAY) {
        shouldSendTelemetry = true;
    }

    if (shouldSendTelemetry) {
        mavlinkTxReserve = MAVLINK_TX_REPLY_RESERVE;
        processMAVLinkTelemetry(radioReporting);
        mavlinkProcessArmingStatusText();
        mavlinkTxReserve = 0;
        lastMavlinkMessageTime = now;
    }
}

#endif
