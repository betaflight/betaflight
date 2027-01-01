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

#pragma once

#include "common/time.h"

#include "pg/mavlink_gcs.h"

#define MIN_MAVLINK_TELEMETRY_UPDATE_INTERVAL_MS 20
#define MAVLINK_SYSTEM_ID (mavlinkGcsConfig()->fcSysid) // reads the mavlink_sysid setting

void initMAVLinkTelemetry(void);
void handleMAVLinkTelemetry(void);
void checkMAVLinkTelemetryState(void);

void freeMAVLinkTelemetryPort(void);
void configureMAVLinkTelemetryPort(void);

bool mavlinkGcsSeen(void);
bool mavlinkGcsIsFresh(timeMs_t currentTimeMs);
bool mavlinkGcsLostFor(timeMs_t currentTimeMs, timeMs_t periodMs);
timeMs_t mavlinkGcsLastSeenMs(void);
bool mavlinkIsGcsSysid(uint32_t sysid);
#ifdef USE_TELEMETRY_MAVLINK
bool mavlinkMissionStartPending(void);
#else
static inline bool mavlinkMissionStartPending(void) { return false; }
#endif
void mavlinkRxPortRadioStatus(uint8_t txbuf);

// Forward-typedef so consumers can hold pointers without dragging in
// common/mavlink.h (which carries -Wpedantic-noisy unnamed unions). When the
// full MAVLink headers are already in the translation unit they provide the real
// (identical) typedef, so skip ours to avoid a -Wtypedef-redefinition clash
// under stricter compilers. MAVLINK_MAX_PAYLOAD_LEN is defined by mavlink_types.h.
#ifndef MAVLINK_MAX_PAYLOAD_LEN
typedef struct __mavlink_message mavlink_message_t;
#endif

// Pack a fully-formed mavlink_message_t into the shared TX buffer and write it
// to the open MAVLink serial port. Implemented in telemetry/mavlink.c; shared
// with telemetry/mavlink_mission.c so the mission module reuses the same
// buffer/port path.
void mavlinkSendMessage(mavlink_message_t *msg);
void mavlinkStreamRatesChanged(void);

// Streams and lists leave room for the largest reply (AUTOPILOT_VERSION), so a reply never waits behind them
#define MAVLINK_TX_REPLY_RESERVE (MAVLINK_NUM_NON_PAYLOAD_BYTES + MAVLINK_MSG_ID_AUTOPILOT_VERSION_LEN)

bool mavlinkTxHasRoom(uint16_t bytes);

typedef struct mavlinkTelemetryOutputMessage_s {
    const uint32_t id;
    const uint8_t stream;
    const timeMs_t fixedInterval;
    const timeMs_t defaultInterval;
    timeMs_t updateInterval;
    timeMs_t updateTime;
    bool intervalSet;
    void (*const sendMessageFunc)(void);
} mavlinkTelemetryOutputMessage_t;
