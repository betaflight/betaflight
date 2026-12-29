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

#include "platform.h"

#include "common/maths.h"

#if defined(USE_TELEMETRY_MAVLINK)

#include "fc/runtime_config.h"

#include "io/gps.h"

#include "telemetry/mavlink_lib.h"
#include "telemetry/mavlink_frame.h"

#define MAVLINK_FRAME_ALT_LIMIT_M 1000000.0f

// The _INT frames are aliases of the plain global frames since MAVLink 2024-03
bool mavlinkFrameIsGlobal(uint8_t frame)
{
    switch (frame) {
    case MAV_FRAME_GLOBAL:
    case MAV_FRAME_GLOBAL_INT:
    case MAV_FRAME_GLOBAL_RELATIVE_ALT:
    case MAV_FRAME_GLOBAL_RELATIVE_ALT_INT:
        return true;
    default:
        return false;
    }
}

bool mavlinkFrameIsRelativeAlt(uint8_t frame)
{
    return frame == MAV_FRAME_GLOBAL_RELATIVE_ALT || frame == MAV_FRAME_GLOBAL_RELATIVE_ALT_INT;
}

mavlinkFrameAltResult_e mavlinkFrameAltToAmslCm(uint8_t frame, float altM, int32_t *altCmAmsl)
{
    if (!floatIsFinite(altM) || fabsf(altM) > MAVLINK_FRAME_ALT_LIMIT_M) {
        return MAVLINK_FRAME_ALT_INVALID;
    }
    const int32_t altCm = lroundf(altM * 100.0f);
    switch (frame) {
    case MAV_FRAME_GLOBAL:
    case MAV_FRAME_GLOBAL_INT:
        *altCmAmsl = altCm;
        return MAVLINK_FRAME_ALT_OK;
    case MAV_FRAME_GLOBAL_RELATIVE_ALT:
    case MAV_FRAME_GLOBAL_RELATIVE_ALT_INT:
#ifdef USE_GPS
        if (STATE(GPS_FIX_HOME)) {
            *altCmAmsl = altCm + GPS_home_llh.altCm;
            return MAVLINK_FRAME_ALT_OK;
        }
#endif
        return MAVLINK_FRAME_ALT_NO_HOME;
    default:
        return MAVLINK_FRAME_ALT_UNSUPPORTED;
    }
}

// A speed in m/s, as a speed in cm/s above 0. Rounded, so that a speed sent back
// to the GCS (a downloaded mission item) is received unchanged.
uint16_t mavlinkSpeedToCmS(float speedMps)
{
    return (uint16_t)lrintf(constrainf(speedMps * 100.0f, 1.0f, UINT16_MAX));
}

// MAV_CMD_DO_CHANGE_SPEED (common.xml): param1 is a SPEED_TYPE, param2 the
// speed in m/s (-1 no change, -2 the default), param3 the throttle in percent
// (-1 no change, -2 the default).
// A multirotor flies an airspeed as a ground speed. A climb or descent speed is
// no horizontal speed, so it is refused. A speed of 0 is no speed to fly at.
// Betaflight sets no throttle: a throttle change is refused, and only "no change",
// "default" and 0 (the value that GCSes send when they set no throttle) are accepted.
// Each param is checked as finite before it is compared: the firmware builds with
// -ffast-math, so a comparison with a NaN has no defined result.
mavlinkChangeSpeedResult_e mavlinkDecodeChangeSpeed(float speedType, float speedMps, float throttle, uint16_t *speedCmS)
{
    if (!floatIsFinite(speedType) || (speedType != SPEED_TYPE_AIRSPEED && speedType != SPEED_TYPE_GROUNDSPEED)) {
        return MAVLINK_SPEED_INVALID_TYPE;
    }
    if (!floatIsFinite(throttle) || (throttle != -1.0f && throttle != -2.0f && throttle != 0.0f)) {
        return MAVLINK_SPEED_INVALID_THROTTLE;
    }
    if (!floatIsFinite(speedMps)) {
        return MAVLINK_SPEED_INVALID_SPEED;
    }
    if (speedMps == -1.0f) {
        return MAVLINK_SPEED_NO_CHANGE;
    }
    if (speedMps == -2.0f) {
        return MAVLINK_SPEED_DEFAULT;
    }
    if (speedMps <= 0.0f) {
        return MAVLINK_SPEED_INVALID_SPEED;
    }
    *speedCmS = mavlinkSpeedToCmS(speedMps);
    return MAVLINK_SPEED_SET;
}

#endif
