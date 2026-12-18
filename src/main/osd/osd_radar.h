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

#include "osd/osd_elements.h"

#if ENABLE_RADAR

// One peer at a time in a fixed place, moving to the next every radar_peer_time seconds
void osdElementRadarPeer(osdElementParms_t *element);

// A fixed readout for one peer: OSD_RADAR_PEER_1 is peer A, OSD_RADAR_PEER_2 is peer B, ...
void osdElementRadarPeerFixed(osdElementParms_t *element);

// Peers, home and the next waypoint drawn where they are in the camera view
void osdElementRadarHud(osdElementParms_t *element);
void osdElementRadarHudHome(osdElementParms_t *element);
#if ENABLE_FLIGHT_PLAN
void osdElementRadarHudWaypoint(osdElementParms_t *element);
#endif

// Called when an OSD refresh has drawn its last element: the next refresh starts with an empty HUD
void osdResetHud(void);

// Called when the active element list is rebuilt
void osdResetRadarHud(void);

#endif // ENABLE_RADAR
