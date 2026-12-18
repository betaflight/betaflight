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

#if ENABLE_TELEMETRY_MAVLINK_PARAM

#include "common/maths.h"
#include "common/utils.h"

#include "cli/settings_value.h"

#include "fc/parameter_names.h"

#include "telemetry/mavlink_lib.h"

#include "telemetry/mavlink.h"
#include "telemetry/mavlink_param.h"

#define MAVLINK_COMPONENT_ID MAV_COMP_ID_AUTOPILOT1
#define PARAM_ID_LEN MAVLINK_MSG_PARAM_VALUE_FIELD_PARAM_ID_LEN
#define PARAM_VALUE_FRAME_LEN (MAVLINK_NUM_NON_PAYLOAD_BYTES + MAVLINK_MSG_ID_PARAM_VALUE_LEN)
#define PARAM_ERROR_FRAME_LEN (MAVLINK_NUM_NON_PAYLOAD_BYTES + MAVLINK_MSG_ID_PARAM_ERROR_LEN)

typedef struct mavParam_s {
    const char *name;
    const char *setting;
    bool streamRate;
} mavParam_t;

// A setting not built into this firmware is left out of the list
static const mavParam_t mavParams[] = {
    { "GCS_SYSID",       "mavlink_gcs_sysid",                   false },
    { "GCS_FS_TIMEOUT",  "mavlink_gcs_fs_timeout",              false },
    { "GCS_FS_ACTION",   "mavlink_gcs_fs_action",               false },
    { "AP_MAX_VEL",      PARAM_NAME_AP_MAX_VELOCITY,            false },
    { "AP_MAX_ANGLE",    PARAM_NAME_AP_MAX_ANGLE,               false },
    { "AP_HOVER_THR",    PARAM_NAME_AP_HOVER_THROTTLE,          false },
    { "AP_LAND_ALT",     PARAM_NAME_AP_LANDING_ALTITUDE_M,      false },
    { "AP_LAND_RATE",    PARAM_NAME_AP_LANDING_DESCENT_RATE,    false },
    { "AP_MIN_NAV_ALT",  PARAM_NAME_AP_MIN_NAV_ALTITUDE_M,      false },
    { "AP_YAW_MODE",     PARAM_NAME_AP_YAW_MODE,                false },
    { "AP_RX_LOSS",      PARAM_NAME_AP_RX_LOSS_POLICY,          false },
    { "AP_MAX_DIST",     PARAM_NAME_AP_MAX_DISTANCE_FROM_HOME,  false },
    { "AP_FENCE_ACTION", PARAM_NAME_AP_GEOFENCE_ACTION,         false },
    { "WP_RADIUS",       PARAM_NAME_AP_WAYPOINT_ARRIVAL_RADIUS, false },
    { "WP_HOLD_RADIUS",  PARAM_NAME_AP_WAYPOINT_HOLD_RADIUS,    false },
    { "WP_ORBIT_RADIUS", PARAM_NAME_AP_HOLD_ORBIT_RADIUS,       false },
    { "SR_EXT_STAT",     "mavlink_ext_status_rate",             true },
    { "SR_RC_CHAN",      "mavlink_rc_chan_rate",                true },
    { "SR_POS",          "mavlink_pos_rate",                    true },
    { "SR_EXTRA1",       "mavlink_extra1_rate",                 true },
    { "SR_EXTRA2",       "mavlink_extra2_rate",                 true },
    { "SR_EXTRA3",       "mavlink_extra3_rate",                 true },
};

static struct {
    bool resolved;
    uint16_t count;
    const clivalue_t *setting[ARRAYLEN(mavParams)];
    uint8_t param[ARRAYLEN(mavParams)];
    bool listing;
    uint16_t nextListIndex;
} p;

static mavlink_message_t txMsg;

void mavParamInit(void)
{
    if (!p.resolved) {
        for (unsigned i = 0; i < ARRAYLEN(mavParams); i++) {
            const clivalue_t *var = settingFind(mavParams[i].setting);
            if (var && settingIsNumeric(var)) {
                p.setting[p.count] = var;
                p.param[p.count] = i;
                p.count++;
            }
        }
        p.resolved = true;
    }
    p.listing = false;
}

uint16_t mavParamCount(void)
{
    return p.count;
}

static bool targetIsUs(uint8_t targetSystem, uint8_t targetComponent)
{
    return (!targetSystem || targetSystem == MAVLINK_SYSTEM_ID) && (!targetComponent || targetComponent == MAVLINK_COMPONENT_ID);
}

static uint8_t paramType(const clivalue_t *var)
{
    switch (var->type & VALUE_TYPE_MASK) {
    case VAR_UINT8:
        return MAV_PARAM_TYPE_UINT8;
    case VAR_INT8:
        return MAV_PARAM_TYPE_INT8;
    case VAR_UINT16:
        return MAV_PARAM_TYPE_UINT16;
    case VAR_INT16:
        return MAV_PARAM_TYPE_INT16;
    case VAR_UINT32:
        return MAV_PARAM_TYPE_UINT32;
    case VAR_INT32:
    default:
        return MAV_PARAM_TYPE_INT32;
    }
}

// MAVLink copies a full 16 bytes of the id, so a short name needs padding
static void copyParamId(char *id, const char *name)
{
    memset(id, 0, PARAM_ID_LEN);
    memcpy(id, name, strnlen(name, PARAM_ID_LEN));
}

static int findParam(const char *id)
{
    for (unsigned i = 0; i < p.count; i++) {
        if (strncmp(id, mavParams[p.param[i]].name, PARAM_ID_LEN) == 0) {
            return i;
        }
    }
    return -1;
}

// A reply that does not fit is dropped; the GCS asks again
static void sendValue(uint16_t index)
{
    if (!mavlinkTxHasRoom(PARAM_VALUE_FRAME_LEN)) {
        return;
    }
    const clivalue_t *var = p.setting[index];
    int64_t value = 0;
    settingGetValue(var, &value);

    mavlink_param_union_t encoded = { .param_uint32 = 0 };
    const uint8_t type = paramType(var);
    switch (type) {
    case MAV_PARAM_TYPE_UINT8:
        encoded.param_uint8 = (uint8_t)value;
        break;
    case MAV_PARAM_TYPE_INT8:
        encoded.param_int8 = (int8_t)value;
        break;
    case MAV_PARAM_TYPE_UINT16:
        encoded.param_uint16 = (uint16_t)value;
        break;
    case MAV_PARAM_TYPE_INT16:
        encoded.param_int16 = (int16_t)value;
        break;
    case MAV_PARAM_TYPE_UINT32:
        encoded.param_uint32 = (uint32_t)value;
        break;
    default:
        encoded.param_int32 = (int32_t)value;
        break;
    }

    char id[PARAM_ID_LEN];
    copyParamId(id, mavParams[p.param[index]].name);
    mavlink_msg_param_value_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &txMsg, id, encoded.param_float, type, p.count, index);
    mavlinkSendMessage(&txMsg);
}

static void sendError(const mavlink_message_t *msg, const char *rxId, int16_t index, uint8_t error)
{
    if (!mavlinkTxHasRoom(PARAM_ERROR_FRAME_LEN)) {
        return;
    }
    char id[PARAM_ID_LEN];
    memcpy(id, rxId, PARAM_ID_LEN);
    mavlink_msg_param_error_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &txMsg, msg->sysid, msg->compid, id, index, error);
    mavlinkSendMessage(&txMsg);
}

static bool decodeValue(float raw, uint8_t type, int64_t *value)
{
    mavlink_param_union_t encoded = { .param_float = raw };
    switch (type) {
    case MAV_PARAM_TYPE_UINT8:
        *value = encoded.param_uint8;
        return true;
    case MAV_PARAM_TYPE_INT8:
        *value = encoded.param_int8;
        return true;
    case MAV_PARAM_TYPE_UINT16:
        *value = encoded.param_uint16;
        return true;
    case MAV_PARAM_TYPE_INT16:
        *value = encoded.param_int16;
        return true;
    case MAV_PARAM_TYPE_UINT32:
        *value = encoded.param_uint32;
        return true;
    case MAV_PARAM_TYPE_INT32:
        *value = encoded.param_int32;
        return true;
    case MAV_PARAM_TYPE_REAL32:
        if (!floatIsFinite(raw) || fabsf(raw) > (float)UINT32_MAX) {
            return false;
        }
        *value = (int64_t)roundf(raw);
        return true;
    default:
        return false;
    }
}

static void handleRequestList(const mavlink_message_t *msg)
{
    mavlink_param_request_list_t list;
    mavlink_msg_param_request_list_decode(msg, &list);
    if (!targetIsUs(list.target_system, list.target_component)) {
        return;
    }
    p.nextListIndex = 0;
    p.listing = p.count > 0;
}

static void handleRequestRead(const mavlink_message_t *msg)
{
    mavlink_param_request_read_t read;
    mavlink_msg_param_request_read_decode(msg, &read);
    if (!targetIsUs(read.target_system, read.target_component)) {
        return;
    }
    const int index = (read.param_index < 0) ? findParam(read.param_id)
        : (read.param_index < p.count) ? read.param_index : -1;
    if (index < 0) {
        sendError(msg, read.param_id, read.param_index, MAV_PARAM_ERROR_DOES_NOT_EXIST);
        return;
    }
    sendValue(index);
}

static void handleSet(const mavlink_message_t *msg)
{
    mavlink_param_set_t set;
    mavlink_msg_param_set_decode(msg, &set);
    if (!targetIsUs(set.target_system, set.target_component)) {
        return;
    }
    const int index = findParam(set.param_id);
    if (index < 0) {
        sendError(msg, set.param_id, -1, MAV_PARAM_ERROR_DOES_NOT_EXIST);
        return;
    }
    int64_t value;
    if (!decodeValue(set.param_value, set.param_type, &value)) {
        sendError(msg, set.param_id, index, MAV_PARAM_ERROR_TYPE_MISMATCH);
    } else if (!settingSetValue(p.setting[index], value)) {
        sendError(msg, set.param_id, index, MAV_PARAM_ERROR_VALUE_OUT_OF_RANGE);
    } else if (mavParams[p.param[index]].streamRate) {
        mavlinkStreamRatesChanged();
    }
    sendValue(index);
}

bool mavParamHandleMessage(const mavlink_message_t *msg)
{
    switch (msg->msgid) {
    case MAVLINK_MSG_ID_PARAM_REQUEST_LIST:
        handleRequestList(msg);
        return true;
    case MAVLINK_MSG_ID_PARAM_REQUEST_READ:
        handleRequestRead(msg);
        return true;
    case MAVLINK_MSG_ID_PARAM_SET:
        handleSet(msg);
        return true;
    default:
        return false;
    }
}

bool mavParamSendNext(void)
{
    if (!p.listing || !mavlinkTxHasRoom(PARAM_VALUE_FRAME_LEN)) {
        return false;
    }
    sendValue(p.nextListIndex++);
    p.listing = p.nextListIndex < p.count;
    return true;
}

#endif
