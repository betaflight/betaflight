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

#if ENABLE_RADAR

#include "common/maths.h"
#include "common/streambuf.h"

#include "io/radar.h"

static radarPeer_t radarPeers[RADAR_MAX_PEERS];

static bool isPeerIdValid(uint8_t id)
{
    return id >= 1 && id <= RADAR_MAX_PEERS;
}

static bool isPeerUsable(const radarPeer_t *peer, timeMs_t nowMs)
{
    return peer->lastUpdateMs != 0
        && cmpTimeMs(nowMs, peer->lastUpdateMs) <= RADAR_PEER_TIMEOUT_MS
        && peer->state != RADAR_PEER_STATE_LOST
        && (peer->llh.lat != 0 || peer->llh.lon != 0);
}

// The altitude limit keeps the height difference to our own altitude far from int32_t overflow
static bool isPositionValid(int32_t lat, int32_t lon, int32_t altCm)
{
    return lat >= -90 * GPS_DEGREES_DIVIDER && lat <= 90 * GPS_DEGREES_DIVIDER
        && lon >= -180 * GPS_DEGREES_DIVIDER && lon <= 180 * GPS_DEGREES_DIVIDER
        && altCm >= -RADAR_MAX_ALTITUDE_CM && altCm <= RADAR_MAX_ALTITUDE_CM;
}

/*
 * Payload: id(u8) state(u8) lat(i32) lon(i32) alt_cm(i32) heading_deg(u16) speed_cms(u16) lq(u8).
 * No element shows heading, speed or link quality, so they are not read.
 */
bool radarReceivePos(sbuf_t *src, timeMs_t nowMs)
{
    const bool isComplete = (sbufBytesRemaining(src) >= RADAR_POS_PAYLOAD_SIZE);

    if (isComplete) {
        const uint8_t id = sbufReadU8(src);
        const uint8_t state = sbufReadU8(src);
        const int32_t lat = (int32_t)sbufReadU32(src);
        const int32_t lon = (int32_t)sbufReadU32(src);
        const int32_t altCm = (int32_t)sbufReadU32(src);
        // A peer id outside 1..RADAR_MAX_PEERS is ignored
        if (isPeerIdValid(id)) {
            radarPeer_t *peer = &radarPeers[id - 1];

            if (isPositionValid(lat, lon, altCm)) {
                peer->state = state;
                peer->llh.lat = lat;
                peer->llh.lon = lon;
                peer->llh.altCm = altCm;
                // 0 is reserved for "never received"
                peer->lastUpdateMs = (nowMs != 0) ? nowMs : 1;
            } else if (state == RADAR_PEER_STATE_LOST) {
                // A lost peer is hidden at once, but its last valid position and update time are kept
                peer->state = state;
            }
        }
    }

    return isComplete;
}

const radarPeer_t *radarFindPeer(uint8_t id, timeMs_t nowMs)
{
    const radarPeer_t *peer = NULL;

    if (isPeerIdValid(id) && isPeerUsable(&radarPeers[id - 1], nowMs)) {
        peer = &radarPeers[id - 1];
    }

    return peer;
}

uint8_t radarGetNextPeerId(uint8_t currentId, timeMs_t nowMs)
{
    uint8_t nextId = 0;

    for (unsigned i = 1; i <= RADAR_MAX_PEERS && nextId == 0; i++) {
        const uint8_t id = (currentId + i - 1) % RADAR_MAX_PEERS + 1;
        if (radarFindPeer(id, nowMs)) {
            nextId = id;
        }
    }

    return nextId;
}

char radarGetPeerLetter(uint8_t id)
{
    return (isPeerIdValid(id)) ? 'A' + id - 1 : '-';
}

bool radarHudProject(int *col, int *row, const radarHudGeometry_t *geometry,
                     int relBearingDeg, uint32_t distanceM, int32_t altDiffM, int pitchDeg)
{
    const int minX = geometry->marginH + 2;
    const int maxX = geometry->cols - geometry->marginH - 3;
    const int minY = geometry->marginV;
    const int maxY = geometry->rows - geometry->marginV - 2;
    const int centreX = geometry->cols / 2;
    const int centreY = geometry->rows / 2;
    const int halfFovH = geometry->cameraFovH / 2;
    const int halfFovV = geometry->cameraFovV / 2;
    bool isInView = false;

    *col = (relBearingDeg > 0) ? maxX : minX;
    *row = centreY - 1;

    if (relBearingDeg > -halfFovH && relBearingDeg < halfFovH) {
        const float scaledX = sin_approx(DEGREES_TO_RADIANS(relBearingDeg)) / sin_approx(DEGREES_TO_RADIANS(halfFovH));
        // INAV scales by a fixed 15 columns (a 30 column SD canvas); half the canvas keeps HD in proportion
        const int x = centreX + lrintf((geometry->cols / 2) * scaledX);

        if (x >= minX && x <= maxX) {
            const float peerAngleDeg = RADIANS_TO_DEGREES(atan2_approx(-altDiffM, distanceM));
            // Clamp before the sine: past +-90 degrees the sine falls again and the marker would
            // move back to the centre instead of staying on the top or bottom edge
            const float errorY = constrainf(peerAngleDeg - pitchDeg + geometry->cameraUptilt, -90.0f, 90.0f);
            const float scaledY = sin_approx(DEGREES_TO_RADIANS(errorY)) / sin_approx(DEGREES_TO_RADIANS(halfFovV));

            *col = x;
            *row = constrain(centreY + lrintf((geometry->rows / 2) * scaledY), minY, maxY - 1);
            isInView = true;
        }
    }

    return isInView;
}

void radarResetForTest(void)
{
    memset(radarPeers, 0, sizeof(radarPeers));
}

#endif // ENABLE_RADAR
