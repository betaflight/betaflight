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
#include "common/printf.h"

#include "drivers/display.h"
#include "drivers/osd_symbols.h"
#include "drivers/time.h"

#include "fc/runtime_config.h"

#include "flight/imu.h"
#include "flight/position.h"

#include "io/gps.h"
#include "io/radar.h"

#include "osd/osd.h"
#include "osd/osd_elements.h"
#include "osd/osd_radar.h"

#if ENABLE_FLIGHT_PLAN
#include "pg/flight_plan.h"
#endif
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
static void osdRadarDistanceBearing(const gpsLocation_t *to, uint32_t *distanceCm, int32_t *bearingCentiDeg)
{
    const float cosLat = cos_approx(DEGREES_TO_RADIANS((float)gpsSol.llh.lat / GPS_DEGREES_DIVIDER));

    GPS_distance_cm_bearing_cosLat(&gpsSol.llh, to, cosLat, false, distanceCm, bearingCentiDeg);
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

    osdRadarDistanceBearing(&peer->llh, &distanceCm, &bearingCentiDeg);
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

/* A fixed readout for one peer: Radar Peer 1 is always peer A, Radar Peer 2 is peer B, ... */
void osdElementRadarPeerFixed(osdElementParms_t *element)
{
    const uint8_t peerId = element->item - OSD_RADAR_PEER_1 + 1;
    const radarPeer_t *peer = radarFindPeer(peerId, millis());

    if (peer && osdIsRadarUsable()) {
        osdFormatRadarPeer(element->buff, peerId, peer);
    } else {
        // keep the letter so the pilot can tell the empty slots apart
        element->buff[0] = radarGetPeerLetter(peerId);
        element->buff[1] = SYM_HYPHEN;
        element->buff[2] = '\0';
    }
}

enum {
    OSD_HUD_MAX_MARKERS = RADAR_MAX_PEERS + 2,  // every peer, home and the next waypoint
    OSD_HUD_LABEL_LENGTH = 6,                   // "WP" + up to three digits + terminator
};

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
 * Every HUD element (peers, home, next waypoint) places its markers in this one list, so a
 * marker added later in an OSD refresh can see the ones already placed and stack clear of them.
 */
static osdRadarHudText_t osdHudTexts[2 * OSD_HUD_MAX_MARKERS];
static unsigned osdHudTextCount;

/* The strings one HUD element owns in osdHudTexts, and how far it has got in writing them */
typedef struct osdHudSlice_s {
    uint8_t start;
    uint8_t count;
    uint8_t index;
} osdHudSlice_t;

static osdHudSlice_t osdHudPeerSlice;
static osdHudSlice_t osdHudHomeSlice;
#if ENABLE_FLIGHT_PLAN
static osdHudSlice_t osdHudWaypointSlice;
#endif

void osdResetHud(void)
{
    osdHudTextCount = 0;
}

void osdResetRadarHud(void)
{
    osdResetHud();
    osdRadarReadoutPeerId = 0;
    osdRadarReadoutSwitchMs = 0;
    osdHudPeerSlice.index = 0;
    osdHudHomeSlice.index = 0;
#if ENABLE_FLIGHT_PLAN
    osdHudWaypointSlice.index = 0;
#endif
}

static radarHudGeometry_t osdGetHudGeometry(const displayPort_t *displayPort)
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

    return geometry;
}

/* The detail line alternates between the height difference and the distance */
static bool osdIsHudShowingAltitude(void)
{
    const radarConfig_t *config = radarConfig();
    const unsigned cycleS = config->hudAltTimeS + config->hudDistTimeS;

    return (millis() / 1000) % cycleS < config->hudAltTimeS;
}

/*
 * Adds the marker and detail line for one point (a peer, home or a waypoint) to the HUD.
 * Returns true if it was added, false if it did not fit on the canvas or the HUD is full.
 */
static bool osdAddHudMarker(const displayPort_t *displayPort, const char *label, int relBearingDeg,
                            uint32_t distanceM, int32_t altitudeDiffCm)
{
    const radarHudGeometry_t geometry = osdGetHudGeometry(displayPort);
    const int pitchDeg = DECIDEGREES_TO_DEGREES(attitude.values.pitch);
    bool isAdded = false;
    int col;
    int row;

    if (osdHudTextCount + 2 <= ARRAYLEN(osdHudTexts)) {
        osdRadarHudText_t *marker = &osdHudTexts[osdHudTextCount];
        osdRadarHudText_t *detail = &osdHudTexts[osdHudTextCount + 1];
        const size_t labelLength = strlen(label);

        radarHudProject(&col, &row, &geometry, relBearingDeg, distanceM, altitudeDiffCm / 100, pitchDeg);

        memcpy(marker->text, label, labelLength);
        marker->text[labelLength] = osdGetDirectionSymbolFromHeading(relBearingDeg);
        marker->text[labelLength + 1] = '\0';
        if (osdIsHudShowingAltitude()) {
            osdFormatRadarAltitude(detail->text, altitudeDiffCm);
        } else {
            osdFormatDistanceString(detail->text, distanceM, SYM_NONE);
        }

        // The detail line starts one column to the left of the marker. Near the right edge it
        // moves further left, so that it ends on the last column of the canvas. A long label
        // such as "WP12" moves the marker left in the same way.
        marker->col = MAX(MIN(col, geometry.cols - (int)strlen(marker->text)), 0);
        detail->col = MAX(MIN(col - 1, geometry.cols - (int)strlen(detail->text)), 0);
        osdSetRadarHudRow(marker, detail, row);

        // Clashing markers stack downwards from above the centre, but not from inside the top margin.
        // The search tries each row, because a marker without a valid row is not drawn.
        if (osdIsRadarHudSpaceTaken(osdHudTexts, osdHudTextCount, marker, detail)) {
            row = MAX(geometry.rows / 2 - 3, geometry.marginV);
            osdSetRadarHudRow(marker, detail, row);
            while (row < geometry.rows && osdIsRadarHudSpaceTaken(osdHudTexts, osdHudTextCount, marker, detail)) {
                row++;
                osdSetRadarHudRow(marker, detail, row);
            }
        }

        if (osdCanPlaceRadarHudPair(osdHudTexts, osdHudTextCount, marker, detail, &geometry)) {
            osdHudTextCount += 2;
            isAdded = true;
        }
    }

    return isAdded;
}

/* Adds one peer to the HUD. Returns false when it is out of range or did not fit. */
static bool osdAddRadarHudPeer(const displayPort_t *displayPort, uint8_t peerId, const radarPeer_t *peer)
{
    const radarConfig_t *config = radarConfig();
    const char label[] = { radarGetPeerLetter(peerId), '\0' };
    uint32_t distanceCm;
    int32_t bearingCentiDeg;
    bool isAdded = false;

    osdRadarDistanceBearing(&peer->llh, &distanceCm, &bearingCentiDeg);

    const uint32_t distanceM = distanceCm / 100;

    if (distanceM >= config->hudRangeMinM && distanceM <= config->hudRangeMaxM) {
        isAdded = osdAddHudMarker(displayPort, label, osdRadarRelativeBearing(bearingCentiDeg), distanceM,
                                  osdRadarAltitudeDiffCm(peer->llh.altCm));
    }

    return isAdded;
}

static void osdAddRadarHudPeers(const displayPort_t *displayPort)
{
    const radarConfig_t *config = radarConfig();
    const timeMs_t nowMs = millis();
    const bool isUsable = osdIsRadarUsable();
    unsigned drawn = 0;

    for (uint8_t peerId = 1; isUsable && peerId <= RADAR_MAX_PEERS && drawn < config->hudMaxPeers; peerId++) {
        const radarPeer_t *peer = radarFindPeer(peerId, nowMs);

        if (peer && osdAddRadarHudPeer(displayPort, peerId, peer)) {
            drawn++;
        }
    }
}

/*
 * Home drawn as the home icon where it is in the camera view. Hidden closer than radar_hud_range_min.
 * The icon, not a letter: peers use the letters A to H.
 */
static void osdAddHudHome(const displayPort_t *displayPort)
{
    if (osdIsRadarUsable() && STATE(GPS_FIX_HOME) && GPS_distanceToHome >= radarConfig()->hudRangeMinM) {
        const int relBearingDeg = lrintf(wrapDeg180f((GPS_directionToHome - attitude.values.yaw) / 10.0f));
        const char label[] = { SYM_HOMEFLAG, '\0' };

        // altitude is measured from the home point, so home is that far below (or above) us
        osdAddHudMarker(displayPort, label, relBearingDeg, GPS_distanceToHome, -getEstimatedAltitudeCm());
    }
}

#if ENABLE_FLIGHT_PLAN
/*
 * The next waypoint with a position, drawn as "WP<number>" where it is in the camera view.
 * Waypoints that only change altitude, wait or set a yaw rate have no position and are skipped.
 */
static void osdAddHudWaypoint(const displayPort_t *displayPort)
{
    const flightPlanConfig_t *plan = flightPlanConfig();
    const uint8_t count = plan->waypointCount;

    if (osdIsRadarUsable() && count > 0) {
        uint8_t index = osdWpCurrentIndex(count);

        while (index < count && plan->waypoints[index].type >= WAYPOINT_TYPE_ALT_CHANGE) {
            index++;
        }

        if (index < count) {
            const waypoint_t *waypoint = &plan->waypoints[index];
            const gpsLocation_t target = { .lat = waypoint->latitude, .lon = waypoint->longitude, .altCm = waypoint->altitude };
            char label[OSD_HUD_LABEL_LENGTH];
            uint32_t distanceCm;
            int32_t bearingCentiDeg;

            osdRadarDistanceBearing(&target, &distanceCm, &bearingCentiDeg);

            const uint32_t distanceM = distanceCm / 100;

            if (distanceM >= radarConfig()->hudRangeMinM) {
                tfp_sprintf(label, "WP%u", index + 1);
                osdAddHudMarker(displayPort, label, osdRadarRelativeBearing(bearingCentiDeg), distanceM,
                                osdRadarAltitudeDiffCm(target.altCm));
            }
        }
    }
}
#endif

/*
 * Writes one string of a HUD element per call. The element reports itself as not yet
 * rendered until every string it owns has been written.
 */
static void osdDrawHudSlice(osdElementParms_t *element, osdHudSlice_t *slice)
{
    if (slice->count == 0) {
        element->drawElement = false;
    } else {
        const osdRadarHudText_t *text = &osdHudTexts[slice->start + slice->index];

        element->elemPosX = text->col;
        element->elemPosY = text->row;
        strcpy(element->buff, text->text);
        slice->index++;
        if (slice->index < slice->count) {
            element->rendered = false;
        } else {
            slice->index = 0;
        }
    }
}

/*
 * The HUD elements draw points where they are in the camera view, following INAV's HUD.
 * The element position is not used.
 */
void osdElementRadarHud(osdElementParms_t *element)
{
    if (osdHudPeerSlice.index == 0) {
        osdHudPeerSlice.start = osdHudTextCount;
        osdAddRadarHudPeers(element->osdDisplayPort);
        osdHudPeerSlice.count = osdHudTextCount - osdHudPeerSlice.start;
    }

    osdDrawHudSlice(element, &osdHudPeerSlice);
}

void osdElementRadarHudHome(osdElementParms_t *element)
{
    if (osdHudHomeSlice.index == 0) {
        osdHudHomeSlice.start = osdHudTextCount;
        osdAddHudHome(element->osdDisplayPort);
        osdHudHomeSlice.count = osdHudTextCount - osdHudHomeSlice.start;
    }

    osdDrawHudSlice(element, &osdHudHomeSlice);
}

#if ENABLE_FLIGHT_PLAN
void osdElementRadarHudWaypoint(osdElementParms_t *element)
{
    if (osdHudWaypointSlice.index == 0) {
        osdHudWaypointSlice.start = osdHudTextCount;
        osdAddHudWaypoint(element->osdDisplayPort);
        osdHudWaypointSlice.count = osdHudTextCount - osdHudWaypointSlice.start;
    }

    osdDrawHudSlice(element, &osdHudWaypointSlice);
}
#endif

#endif // ENABLE_RADAR
