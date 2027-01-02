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

#include "platform.h"

#include "common/time.h"

#if ENABLE_TELEMETRY_MAVLINK_MISSION

#include "telemetry/mavlink_lib.h"

void mavMissionInit(void);
bool mavMissionHandleMessage(const mavlink_message_t *msg);
void mavMissionUpdate(timeMs_t nowMs);
void mavMissionSendCurrent(void);
void mavMissionSaveIfDisarmed(void);
// Stored waypoint index to start item seq at; a DO_CHANGE_SPEED item gives the
// waypoint it leads, and a YAW_RATE just before is included. False past the
// last waypoint.
bool mavMissionItemToWaypointIndex(uint16_t seq, uint8_t *index);
// Number of MAVLink mission items, the DO_CHANGE_SPEED items included.
uint16_t mavMissionItemCount(void);
// Makes item seq the current one and sends MISSION_CURRENT; a negative seq keeps the
// current item. A completed mission flies again from the item set, or with a reset from
// the current one. Returns a MAV_RESULT.
uint8_t mavMissionSetCurrent(int32_t seq, bool reset);

#endif
