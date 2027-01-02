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

#include "drivers/display.h"
#include "drivers/osd_symbols.h"
#include "drivers/time.h"

#include "fc/runtime_config.h"

#include "flight/imu.h"

#include "io/gps.h"
#include "io/radar.h"

#include "osd/osd.h"
#include "osd/osd_elements.h"
#include "osd/osd_radar.h"

#include "pg/radar.h"

/*
 * Peers are only drawn once heading is trusted: without a compass it comes from the
 * GPS course, and an arrow pointing the wrong way is worse than no arrow.
 */
static bool osdIsRadarUsable(void)
{
    return STATE(GPS_FIX) && imuIsHeadingValid();
}

/*
 * GPS_cosLat is set only when the home position is reset, so the longitude is scaled
 * by our own latitude. Radar then works without a home position too.
 */
static void osdRadarDistanceBearing(const radarPeer_t *peer, uint32_t *distanceCm, int32_t *bearingCentiDeg)
{
    const float cosLat = cos_approx(DEGREES_TO_RADIANS((float)gpsSol.llh.lat / GPS_DEGREES_DIVIDER));

    GPS_distance_cm_bearing_cosLat(&gpsSol.llh, &peer->llh, cosLat, false, distanceCm, bearingCentiDeg);
}

static int osdRadarRelativeBearing(int32_t bearingCentiDeg)
{
    return lrintf(wrapDeg180f(bearingCentiDeg / 100.0f - attitude.values.yaw / 10.0f));
}

/*
 * Height of altCm above our own height, in cm.
 * radarReceivePos() limits the peer altitude, but our own altitude comes from the GPS
 * receiver (for example MSP2_SENSOR_GPS) without a range check. Subtract in 64 bits and
 * limit the result, so that the difference and ABS() of it stay inside int32_t.
 */
static int32_t osdRadarAltitudeDiffCm(int32_t altCm)
{
    const int64_t diffCm = (int64_t)altCm - gpsSol.llh.altCm;
    const int64_t limitCm = 2 * (int64_t)RADAR_MAX_ALTITUDE_CM;

    return (int32_t)MAX(MIN(diffCm, limitCm), -limitCm);
}

/* Writes [up/down arrow][height difference][unit] */
static void osdFormatRadarAltitude(char *buff, int32_t altitudeDiffCm)
{
    const float altitudeDiff = osdGetMetersToSelectedUnit(ABS(altitudeDiffCm)) / 100.0f;

    buff[0] = (altitudeDiffCm < 0) ? SYM_ARROW_SMALL_DOWN : SYM_ARROW_SMALL_UP;
    osdPrintFloat(&buff[1], SYM_NONE, altitudeDiff, "", 0, true, osdGetMetersToSelectedUnitSymbol());
}

/* Writes [direction to peer][peer letter][distance][up/down arrow][height difference] */
static void osdFormatRadarPeer(char *buff, uint8_t peerId, const radarPeer_t *peer)
{
    uint32_t distanceCm;
    int32_t bearingCentiDeg;

    osdRadarDistanceBearing(peer, &distanceCm, &bearingCentiDeg);
    buff[0] = osdGetDirectionSymbolFromHeading(osdRadarRelativeBearing(bearingCentiDeg));
    buff[1] = radarGetPeerLetter(peerId);
    osdFormatDistanceString(&buff[2], distanceCm / 100, SYM_NONE);
    osdFormatRadarAltitude(&buff[strlen(buff)], osdRadarAltitudeDiffCm(peer->llh.altCm));
}

// The peer that the readout shows, and the time it moved to that peer. File scope so that they can be reset.
static uint8_t osdRadarReadoutPeerId;
static timeMs_t osdRadarReadoutSwitchMs;

void osdElementRadarPeer(osdElementParms_t *element)
{
    const timeMs_t nowMs = millis();
    const timeDelta_t displayTimeMs = radarConfig()->peerDisplayTimeS * 1000;

    if (!radarFindPeer(osdRadarReadoutPeerId, nowMs) || cmpTimeMs(nowMs, osdRadarReadoutSwitchMs) >= displayTimeMs) {
        osdRadarReadoutPeerId = radarGetNextPeerId(osdRadarReadoutPeerId, nowMs);
        osdRadarReadoutSwitchMs = nowMs;
    }

    const radarPeer_t *peer = radarFindPeer(osdRadarReadoutPeerId, nowMs);

    if (peer && osdIsRadarUsable()) {
        osdFormatRadarPeer(element->buff, osdRadarReadoutPeerId, peer);
    } else {
        element->buff[0] = SYM_HYPHEN;
        element->buff[1] = '\0';
    }
}

/* One string of the HUD: a marker line or the detail line below it */
typedef struct osdRadarHudText_s {
    int col;
    int row;
    char text[OSD_ELEMENT_BUFFER_LENGTH];
} osdRadarHudText_t;

static bool osdRadarHudTextsOverlap(const osdRadarHudText_t *a, const osdRadarHudText_t *b)
{
    return a->row == b->row
        && a->col < b->col + (int)strlen(b->text)
        && b->col < a->col + (int)strlen(a->text);
}

/* True when the marker or the detail line would write over a string that is already placed */
static bool osdIsRadarHudSpaceTaken(const osdRadarHudText_t *texts, unsigned count,
                                    const osdRadarHudText_t *marker, const osdRadarHudText_t *detail)
{
    bool isTaken = false;

    for (unsigned i = 0; i < count && !isTaken; i++) {
        isTaken = osdRadarHudTextsOverlap(&texts[i], marker) || osdRadarHudTextsOverlap(&texts[i], detail);
    }

    return isTaken;
}

/*
 * True when the marker and the detail line are inside the canvas, outside the rows that
 * radar_hud_margin_v keeps clear at the top and bottom, and do not write over a string that is
 * already placed. A canvas that is too small for the margins, or a stack that is full or reaches
 * the bottom margin, gives false.
 */
static bool osdCanPlaceRadarHudPair(const osdRadarHudText_t *texts, unsigned count, const osdRadarHudText_t *marker,
                                    const osdRadarHudText_t *detail, const radarHudGeometry_t *geometry)
{
    return marker->col >= 0
        && marker->row >= geometry->marginV
        && marker->col + (int)strlen(marker->text) <= geometry->cols
        && detail->col + (int)strlen(detail->text) <= geometry->cols
        && detail->row < geometry->rows - geometry->marginV
        && !osdIsRadarHudSpaceTaken(texts, count, marker, detail);
}

/* A marker is two rows: [letter][arrow], and the detail line below it */
static void osdSetRadarHudRow(osdRadarHudText_t *marker, osdRadarHudText_t *detail, int row)
{
    marker->row = row;
    detail->row = row + 1;
}

/*
 * Adds the marker and detail line for one peer to texts[count..count + 1].
 * Returns the number of strings added: 2, or 0 when the peer is out of range.
 */
static unsigned osdAddRadarHudPeer(osdRadarHudText_t *texts, unsigned count, uint8_t peerId, const radarPeer_t *peer,
                                   const radarHudGeometry_t *geometry, bool showAltitude)
{
    const radarConfig_t *config = radarConfig();
    uint32_t distanceCm;
    int32_t bearingCentiDeg;
    unsigned added = 0;

    osdRadarDistanceBearing(peer, &distanceCm, &bearingCentiDeg);

    const uint32_t distanceM = distanceCm / 100;

    if (distanceM >= config->hudRangeMinM && distanceM <= config->hudRangeMaxM) {
        const int relBearingDeg = osdRadarRelativeBearing(bearingCentiDeg);
        const int32_t altitudeDiffCm = osdRadarAltitudeDiffCm(peer->llh.altCm);
        const int pitchDeg = DECIDEGREES_TO_DEGREES(attitude.values.pitch);
        osdRadarHudText_t *marker = &texts[count];
        osdRadarHudText_t *detail = &texts[count + 1];
        int col;
        int row;

        radarHudProject(&col, &row, geometry, relBearingDeg, distanceM, altitudeDiffCm / 100, pitchDeg);

        marker->text[0] = radarGetPeerLetter(peerId);
        marker->text[1] = osdGetDirectionSymbolFromHeading(relBearingDeg);
        marker->text[2] = '\0';
        if (showAltitude) {
            osdFormatRadarAltitude(detail->text, altitudeDiffCm);
        } else {
            osdFormatDistanceString(detail->text, distanceM, SYM_NONE);
        }

        // The detail line starts one column to the left of the marker. Near the right edge it
        // moves further left, so that it ends on the last column of the canvas.
        marker->col = col;
        detail->col = MAX(MIN(col - 1, geometry->cols - (int)strlen(detail->text)), 0);
        osdSetRadarHudRow(marker, detail, row);

        // Clashing markers stack downwards from above the centre, but not from inside the top margin.
        // The search tries each row, because a peer without a valid row is not drawn.
        if (osdIsRadarHudSpaceTaken(texts, count, marker, detail)) {
            row = MAX(geometry->rows / 2 - 3, geometry->marginV);
            osdSetRadarHudRow(marker, detail, row);
            while (row < geometry->rows && osdIsRadarHudSpaceTaken(texts, count, marker, detail)) {
                row++;
                osdSetRadarHudRow(marker, detail, row);
            }
        }

        if (osdCanPlaceRadarHudPair(texts, count, marker, detail, geometry)) {
            added = 2;
        }
    }

    return added;
}

/* Builds this frame's HUD strings and returns how many there are */
static unsigned osdPrepareRadarHud(osdRadarHudText_t *texts, const displayPort_t *displayPort)
{
    const radarConfig_t *config = radarConfig();
    const radarHudGeometry_t geometry = {
        .cols = displayPort->cols,
        .rows = displayPort->rows,
        .cameraFovH = config->cameraFovH,
        .cameraFovV = config->cameraFovV,
        .cameraUptilt = config->cameraUptilt,
        .marginH = config->hudMarginH,
        .marginV = config->hudMarginV,
    };
    const timeMs_t nowMs = millis();
    const unsigned cycleS = config->hudAltTimeS + config->hudDistTimeS;
    const bool showAltitude = (nowMs / 1000) % cycleS < config->hudAltTimeS;
    const bool isUsable = osdIsRadarUsable();
    unsigned count = 0;
    unsigned drawn = 0;

    for (uint8_t peerId = 1; isUsable && peerId <= RADAR_MAX_PEERS && drawn < config->hudMaxPeers; peerId++) {
        const radarPeer_t *peer = radarFindPeer(peerId, nowMs);

        if (peer) {
            const unsigned added = osdAddRadarHudPeer(texts, count, peerId, peer, &geometry, showAltitude);

            count += added;
            drawn += added / 2;
        }
    }

    return count;
}

// The HUD strings of this frame, and the next one to write. File scope so that they can be reset.
static osdRadarHudText_t osdRadarHudTexts[2 * RADAR_MAX_PEERS];
static unsigned osdRadarHudCount;
static unsigned osdRadarHudIndex;

/*
 * Peers drawn where they are in the camera view, following INAV's HUD radar. The element
 * position is not used. Each call writes one string, and the element reports itself as not
 * yet rendered until every string of the frame has been written.
 */
void osdElementRadarHud(osdElementParms_t *element)
{
    if (osdRadarHudIndex == 0) {
        osdRadarHudCount = osdPrepareRadarHud(osdRadarHudTexts, element->osdDisplayPort);
    }

    if (osdRadarHudCount == 0) {
        element->drawElement = false;
    } else {
        const osdRadarHudText_t *text = &osdRadarHudTexts[osdRadarHudIndex];

        element->elemPosX = text->col;
        element->elemPosY = text->row;
        strcpy(element->buff, text->text);
        osdRadarHudIndex++;
        if (osdRadarHudIndex < osdRadarHudCount) {
            element->rendered = false;
        } else {
            osdRadarHudIndex = 0;
        }
    }
}

/*
 * Called when the active element list is rebuilt, for example on an OSD profile change. A HUD
 * that was hidden part way through its strings then starts again from new data, instead of
 * drawing the rest of the strings from the frame that it did not finish. The readout starts
 * again at the first peer.
 */
void osdResetRadarHud(void)
{
    osdRadarHudIndex = 0;
    osdRadarReadoutPeerId = 0;
    osdRadarReadoutSwitchMs = 0;
}

#endif // ENABLE_RADAR
