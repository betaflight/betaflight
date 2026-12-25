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

// Peers drawn where they are in the camera view
void osdElementRadarHud(osdElementParms_t *element);

// Called when the active element list is rebuilt
void osdResetRadarHud(void);

#endif // ENABLE_RADAR
