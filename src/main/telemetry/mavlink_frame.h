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

#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    MAVLINK_FRAME_ALT_OK = 0,
    MAVLINK_FRAME_ALT_INVALID,
    MAVLINK_FRAME_ALT_NO_HOME,
    MAVLINK_FRAME_ALT_UNSUPPORTED,
} mavlinkFrameAltResult_e;

bool mavlinkFrameIsGlobal(uint8_t frame);
bool mavlinkFrameIsRelativeAlt(uint8_t frame);
mavlinkFrameAltResult_e mavlinkFrameAltToAmslCm(uint8_t frame, float altM, int32_t *altCmAmsl);

// MAV_CMD_DO_CHANGE_SPEED, decoded the same way for the command and for a mission item.
typedef enum {
    MAVLINK_SPEED_SET = 0,          // *speedCmS holds the new horizontal speed
    MAVLINK_SPEED_NO_CHANGE,        // speed -1: keep the speed in effect
    MAVLINK_SPEED_DEFAULT,          // speed -2: return to the default speed
    MAVLINK_SPEED_INVALID_TYPE,     // param1 is not an airspeed or a ground speed
    MAVLINK_SPEED_INVALID_SPEED,    // param2 is not a speed above 0, -1 or -2
    MAVLINK_SPEED_INVALID_THROTTLE, // param3 asks for a throttle change
} mavlinkChangeSpeedResult_e;

uint16_t mavlinkSpeedToCmS(float speedMps);
mavlinkChangeSpeedResult_e mavlinkDecodeChangeSpeed(float speedType, float speedMps, float throttle, uint16_t *speedCmS);
