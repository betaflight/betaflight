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
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <string>
#include <vector>

extern "C" {
    #include "platform.h"

    #include "common/maths.h"
    #include "common/streambuf.h"

    #include "drivers/display.h"
    #include "drivers/osd_symbols.h"

    #include "fc/runtime_config.h"

    #include "flight/imu.h"

    #include "io/gps.h"
    #include "io/radar.h"

    #include "osd/osd.h"
    #include "osd/osd_elements.h"
    #include "osd/osd_radar.h"

    #include "pg/flight_plan.h"
    #include "pg/radar.h"
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

// SD canvas, as in radar_unittest.cc
#define SCREEN_COLS 30
#define SCREEN_ROWS 16

// One latitude unit is 1.113195 cm
#define METRES_TO_LAT_UNITS(m) lrintf((m) * 100.0f / EARTH_ANGLE_TO_CM)

static timeMs_t fakeMillis;
static uint8_t testWpIndex;
static int32_t testAltitudeCm;

struct HudText {
    int col;
    int row;
    std::string text;
};

class OsdRadarTest : public ::testing::Test {
protected:
    displayPort_t displayPort;

    void SetUp() override
    {
        radarResetForTest();
        osdResetRadarHud();

        radarConfig_t *config = radarConfigMutable();
        config->peerDisplayTimeS = 3;
        config->hudMaxPeers = 4;
        config->hudRangeMinM = 3;
        config->hudRangeMaxM = 4000;
        config->hudAltTimeS = 0;     // distance on the detail line, unless a test changes it
        config->hudDistTimeS = 3;
        config->cameraFovH = 135;
        config->cameraFovV = 85;
        config->cameraUptilt = 0;
        config->hudMarginH = 3;
        config->hudMarginV = 3;

        stateFlags = GPS_FIX;
        memset(&gpsSol, 0, sizeof(gpsSol));
        memset(&attitude, 0, sizeof(attitude));
        memset(flightPlanConfigMutable(), 0, sizeof(flightPlanConfig_t));
        GPS_distanceToHome = 0;
        GPS_directionToHome = 0;
        testWpIndex = 0;
        testAltitudeCm = 0;

        memset(&displayPort, 0, sizeof(displayPort));
        displayPort.cols = SCREEN_COLS;
        displayPort.rows = SCREEN_ROWS;

        // Peers time out after RADAR_PEER_TIMEOUT_MS, so each test starts well after the last one
        fakeMillis += 100000;
    }

    // Sends a position frame for a peer at an offset from our own position (the equator, so cosLat is 1)
    void addPeer(uint8_t id, float northM, float eastM, float altM)
    {
        uint8_t payload[RADAR_POS_PAYLOAD_SIZE] = { 0 };
        sbuf_t dst;
        sbuf_t src;

        sbufInit(&dst, payload, payload + sizeof(payload));
        sbufWriteU8(&dst, id);
        sbufWriteU8(&dst, RADAR_PEER_STATE_ARMED);
        sbufWriteU32(&dst, METRES_TO_LAT_UNITS(northM));
        sbufWriteU32(&dst, METRES_TO_LAT_UNITS(eastM));
        sbufWriteU32(&dst, lrintf(altM * 100.0f));

        sbufInit(&src, payload, payload + sizeof(payload));
        ASSERT_TRUE(radarReceivePos(&src, fakeMillis));
    }

    // Draws the strings of one HUD element the way osdDrawSingleElement() does: one call for each string
    void drawElement(osdElementDrawFn drawFn, std::vector<HudText> &texts)
    {
        char buff[OSD_ELEMENT_BUFFER_LENGTH];
        osdElementParms_t element;
        int guard = 2 * RADAR_MAX_PEERS + 1;

        do {
            memset(&element, 0, sizeof(element));
            memset(buff, 0, sizeof(buff));
            element.buff = buff;
            element.osdDisplayPort = &displayPort;
            element.drawElement = true;
            element.rendered = true;

            drawFn(&element);

            if (element.drawElement) {
                texts.push_back({ element.elemPosX, element.elemPosY, buff });
            }
        } while (!element.rendered && --guard > 0);
    }

    // One OSD refresh of the peer HUD only
    std::vector<HudText> drawHud(void)
    {
        std::vector<HudText> texts;

        osdResetHud();
        drawElement(osdElementRadarHud, texts);

        return texts;
    }

    // One OSD refresh of all HUD elements, in the order of osdAddActiveElements()
    std::vector<HudText> drawAllHud(void)
    {
        std::vector<HudText> texts;

        osdResetHud();
        drawElement(osdElementRadarHud, texts);
        drawElement(osdElementRadarHudHome, texts);
        drawElement(osdElementRadarHudWaypoint, texts);

        return texts;
    }

    void addWaypoint(uint8_t index, uint8_t type, float northM, float eastM)
    {
        waypoint_t *waypoint = &flightPlanConfigMutable()->waypoints[index];

        waypoint->type = type;
        waypoint->latitude = METRES_TO_LAT_UNITS(northM);
        waypoint->longitude = METRES_TO_LAT_UNITS(eastM);
        if (flightPlanConfig()->waypointCount < index + 1) {
            flightPlanConfigMutable()->waypointCount = index + 1;
        }
    }

    // Returns the peer letter that the readout element shows, or '-' when it shows a hyphen
    char peerReadoutLetter(void)
    {
        char buff[OSD_ELEMENT_BUFFER_LENGTH] = { 0 };
        osdElementParms_t element;

        memset(&element, 0, sizeof(element));
        element.buff = buff;
        osdElementRadarPeer(&element);

        return (buff[0] == SYM_HYPHEN) ? '-' : buff[1];
    }

    // Returns the altitude part of the readout: [up/down arrow][height difference][unit]
    std::string peerReadoutAltitude(void)
    {
        char buff[OSD_ELEMENT_BUFFER_LENGTH] = { 0 };
        osdElementParms_t element;

        memset(&element, 0, sizeof(element));
        element.buff = buff;
        osdElementRadarPeer(&element);
        const std::string text(buff);
        const size_t arrow = text.find_first_of(std::string(1, (char)SYM_ARROW_SMALL_UP) + (char)SYM_ARROW_SMALL_DOWN, 2);
        return (arrow == std::string::npos) ? "" : text.substr(arrow);
    }
};

static bool textsOverlap(const HudText &a, const HudText &b)
{
    return a.row == b.row
        && a.col < b.col + (int)b.text.size()
        && b.col < a.col + (int)a.text.size();
}

static void expectNoOverlap(const std::vector<HudText> &texts)
{
    for (size_t i = 0; i < texts.size(); i++) {
        for (size_t j = i + 1; j < texts.size(); j++) {
            EXPECT_FALSE(textsOverlap(texts[i], texts[j]))
                << "'" << texts[i].text << "' at " << texts[i].col << "," << texts[i].row
                << " and '" << texts[j].text << "' at " << texts[j].col << "," << texts[j].row;
        }
    }
}

TEST_F(OsdRadarTest, PeerAheadIsDrawnAtTheCentre)
{
    addPeer(1, 100, 0, 0);

    const std::vector<HudText> texts = drawHud();

    ASSERT_EQ(2u, texts.size());
    EXPECT_EQ('A', texts[0].text[0]);
    EXPECT_EQ(SCREEN_COLS / 2, texts[0].col);
    EXPECT_EQ(SCREEN_ROWS / 2, texts[0].row);
    // the detail line is below the marker, starting one column to the left
    EXPECT_EQ("100M", texts[1].text);
    EXPECT_EQ(SCREEN_COLS / 2 - 1, texts[1].col);
    EXPECT_EQ(SCREEN_ROWS / 2 + 1, texts[1].row);
}

TEST_F(OsdRadarTest, ClashingPeerMovesDown)
{
    // Both peers are straight ahead at the same height, so both project to the same place
    addPeer(1, 100, 0, 0);
    addPeer(2, 200, 0, 0);

    const std::vector<HudText> texts = drawHud();

    ASSERT_EQ(4u, texts.size());
    EXPECT_EQ(SCREEN_ROWS / 2, texts[0].row);
    // the second marker starts again from above the centre, as in INAV
    EXPECT_EQ('B', texts[2].text[0]);
    EXPECT_EQ(SCREEN_ROWS / 2 - 3, texts[2].row);
    expectNoOverlap(texts);
}

TEST_F(OsdRadarTest, StackedPeersStayOutOfTheVerticalMargins)
{
    // Four peers straight ahead at the same height all project to the same place. The second and
    // third stack to rows 5 and 10. The fourth would stack to row 12, with its detail line on row 13,
    // which is inside the 3 rows that radar_hud_margin_v keeps clear at the bottom, so it is not drawn.
    addPeer(1, 100, 0, 0);
    addPeer(2, 200, 0, 0);
    addPeer(3, 300, 0, 0);
    addPeer(4, 400, 0, 0);

    const std::vector<HudText> texts = drawHud();

    EXPECT_EQ(6u, texts.size());
    for (const HudText &text : texts) {
        EXPECT_GE(text.row, 3) << "'" << text.text << "'";
        EXPECT_LT(text.row, SCREEN_ROWS - 3) << "'" << text.text << "'";
    }
    expectNoOverlap(texts);
}

TEST_F(OsdRadarTest, ThreeStackedPeersFitOnAnNtscCanvas)
{
    // 13 rows with 3 row margins leave rows 3 to 9. The first two peers use rows 6 and 7, and
    // rows 3 and 4. The third peer must use rows 8 and 9.
    displayPort.rows = 13;
    addPeer(1, 100, 0, 0);
    addPeer(2, 200, 0, 0);
    addPeer(3, 300, 0, 0);

    const std::vector<HudText> texts = drawHud();

    ASSERT_EQ(6u, texts.size());
    EXPECT_EQ(6, texts[0].row);
    EXPECT_EQ(3, texts[2].row);
    EXPECT_EQ('C', texts[4].text[0]);
    EXPECT_EQ(8, texts[4].row);
    expectNoOverlap(texts);
}

TEST_F(OsdRadarTest, ClashingPeerStacksBelowTheTopMargin)
{
    // On an 11 row canvas the first peer straight ahead is on row 5. 3 rows above the centre is
    // row 2, inside the 3 rows that radar_hud_margin_v keeps clear at the top, so a clashing peer
    // starts to stack from row 3 and is drawn there.
    displayPort.rows = 11;
    addPeer(1, 100, 0, 0);
    addPeer(2, 200, 0, 0);

    const std::vector<HudText> texts = drawHud();

    ASSERT_EQ(4u, texts.size());
    EXPECT_EQ(5, texts[0].row);
    EXPECT_EQ('B', texts[2].text[0]);
    EXPECT_EQ(3, texts[2].row);
    expectNoOverlap(texts);
}

TEST_F(OsdRadarTest, ParkedPeerInTheTopMarginIsNotDrawn)
{
    // A peer behind is parked one row above the centre. On a 7 row canvas that is row 2, inside the
    // 3 rows that radar_hud_margin_v keeps clear at the top, so it is not drawn.
    displayPort.rows = 7;
    addPeer(1, -100, 0, 0);

    EXPECT_TRUE(drawHud().empty());
}

TEST_F(OsdRadarTest, MarkersFiveColumnsApartWithWideDetailLinesDoNotOverlap)
{
    // Peer A is straight ahead, peer B 18 degrees to the right at the same distance and height.
    // Both markers are on the same row, five columns apart. The altitude detail is six cells
    // wide ([arrow]1000M), so the overlap check must use the width of each string.
    radarConfigMutable()->hudAltTimeS = 3;
    radarConfigMutable()->hudDistTimeS = 3;
    fakeMillis -= fakeMillis % 6000;    // the first 3 s of the 6 s cycle show the altitude
    addPeer(1, 3000, 0, 1000);
    addPeer(2, 3000 * cosf(DEGREES_TO_RADIANS(18)), 3000 * sinf(DEGREES_TO_RADIANS(18)), 1000);

    const std::vector<HudText> texts = drawHud();

    ASSERT_EQ(4u, texts.size());
    EXPECT_EQ(6u, texts[1].text.size());
    // a clash moves a marker to another row, never to another column
    EXPECT_EQ(texts[0].col + 5, texts[2].col);
    expectNoOverlap(texts);
}

TEST_F(OsdRadarTest, DetailLineEndsInsideTheRightEdge)
{
    // With no side margin, a peer off to the right is parked on column cols - 3.
    // The detail line then moves left so that it ends on the last column.
    radarConfigMutable()->hudMarginH = 0;
    addPeer(1, 0, 1000, 0);

    const std::vector<HudText> texts = drawHud();

    ASSERT_EQ(2u, texts.size());
    EXPECT_EQ(SCREEN_COLS - 3, texts[0].col);
    EXPECT_EQ("1000M", texts[1].text);
    EXPECT_EQ(SCREEN_COLS, texts[1].col + (int)texts[1].text.size());
}

TEST_F(OsdRadarTest, CanvasTooNarrowForTheMarginsKeepsTheStringsInside)
{
    // MSP_SET_OSD_CANVAS accepts a 5 column canvas. With the default margins the HUD area has no
    // columns, and a marker parked on the left edge (column 5) would start outside the canvas.
    // A marker moves left so that it ends on the last column (for labels such as "WP12"), so here
    // the pair moves inside the canvas. Every string that is drawn must be inside the canvas.
    displayPort.cols = 5;
    addPeer(1, 100, 0, 0);

    for (const HudText &text : drawHud()) {
        EXPECT_GE(text.col, 0);
        EXPECT_LE(text.col + (int)text.text.size(), 5) << "'" << text.text << "' at " << text.col;
    }
}

TEST_F(OsdRadarTest, PeerToTheRightOnACanvasTooNarrowForTheMarginsKeepsTheStringsInside)
{
    // The same 5 column canvas. A peer to the right is parked on the right edge, which is
    // column -1 with the default margins. The marker moves to column 0, so every string that
    // is drawn must be inside the canvas.
    displayPort.cols = 5;
    addPeer(1, 0, 1000, 0);

    for (const HudText &text : drawHud()) {
        EXPECT_GE(text.col, 0);
        EXPECT_LE(text.col + (int)text.text.size(), 5) << "'" << text.text << "' at " << text.col;
    }
}

TEST_F(OsdRadarTest, CanvasWithOneRowDrawsNothing)
{
    // MSP_SET_OSD_CANVAS accepts a canvas with one row. A peer to the right is parked one row above
    // the centre, which is row -1, so its marker would be above the canvas.
    displayPort.rows = 1;
    addPeer(1, 0, 1000, 0);

    EXPECT_TRUE(drawHud().empty());
}

TEST_F(OsdRadarTest, ClashingPeerUsesAFreeRowBetweenMarkers)
{
    // A tall canvas with peers in one column. Five peers 1000 m ahead at different heights occupy
    // marker rows 13, 17, 21, 25 and 27. A sixth peer projected to row 13 moves down to the free
    // rows 15 and 16, between the first and the second peer.
    displayPort.cols = 50;
    displayPort.rows = 31;
    radarConfigMutable()->hudMarginV = 1;
    radarConfigMutable()->hudMaxPeers = 6;
    addPeer(1, 1000, 0, 90);
    addPeer(2, 1000, 0, -90);
    addPeer(3, 1000, 0, -281);
    addPeer(4, 1000, 0, -504);
    addPeer(5, 1000, 0, -2000);
    addPeer(6, 1000, 0, 90);

    const std::vector<HudText> texts = drawHud();

    ASSERT_EQ(12u, texts.size());
    EXPECT_EQ(13, texts[0].row);
    EXPECT_EQ(17, texts[2].row);
    EXPECT_EQ(21, texts[4].row);
    EXPECT_EQ(25, texts[6].row);
    EXPECT_EQ(27, texts[8].row);
    EXPECT_EQ(15, texts[10].row);
    expectNoOverlap(texts);
}

TEST_F(OsdRadarTest, PeerOutsideTheRangeLimitsIsNotDrawn)
{
    addPeer(1, 2, 0, 0);        // closer than radar_hud_range_min
    addPeer(2, 4100, 0, 0);     // further than radar_hud_range_max

    EXPECT_TRUE(drawHud().empty());

    addPeer(3, 4000, 0, 0);     // on the limit
    EXPECT_EQ(2u, drawHud().size());
}

TEST_F(OsdRadarTest, MaxPeersLimitsTheMarkers)
{
    radarConfigMutable()->hudMaxPeers = 1;
    addPeer(1, 100, 0, 0);
    addPeer(2, 100, 100, 0);

    const std::vector<HudText> texts = drawHud();

    ASSERT_EQ(2u, texts.size());
    EXPECT_EQ('A', texts[0].text[0]);
}

TEST_F(OsdRadarTest, NothingIsDrawnWithoutAGpsFix)
{
    addPeer(1, 100, 0, 0);
    stateFlags = 0;

    EXPECT_TRUE(drawHud().empty());
    EXPECT_EQ('-', peerReadoutLetter());
}

TEST_F(OsdRadarTest, ReadoutMovesToTheNextPeerAfterThePeerTime)
{
    addPeer(1, 100, 0, 0);
    addPeer(2, 200, 0, 0);

    // SetUp() calls osdResetRadarHud(), so the readout starts at the first peer
    const char first = 'A';
    const char second = 'B';
    EXPECT_EQ(first, peerReadoutLetter());

    fakeMillis += radarConfig()->peerDisplayTimeS * 1000 - 1;
    EXPECT_EQ(first, peerReadoutLetter());

    fakeMillis += 1;
    EXPECT_EQ(second, peerReadoutLetter());

    // The module sends again before the peers time out
    fakeMillis += radarConfig()->peerDisplayTimeS * 1000;
    addPeer(1, 100, 0, 0);
    addPeer(2, 200, 0, 0);
    EXPECT_EQ(first, peerReadoutLetter());
}

TEST_F(OsdRadarTest, ExtremeOwnAltitudeGivesALimitedDifference)
{
    // The peer altitude is limited when it is received, but our own GPS altitude is not.
    // With a 32 bit subtraction, these differences overflow and the arrow points the wrong way.
    const std::string limitM = std::to_string(2 * RADAR_MAX_ALTITUDE_CM / 100) + "M";
    const std::string up(1, (char)SYM_ARROW_SMALL_UP);
    const std::string down(1, (char)SYM_ARROW_SMALL_DOWN);

    radarConfigMutable()->hudAltTimeS = 3;
    fakeMillis -= fakeMillis % 6000;    // the first 3 s of the 6 s cycle show the altitude

    addPeer(1, 100, 0, -0.02f);
    gpsSol.llh.altCm = INT32_MAX;
    EXPECT_EQ(down + limitM, peerReadoutAltitude());
    std::vector<HudText> texts = drawHud();
    ASSERT_EQ(2u, texts.size());
    EXPECT_EQ(down + limitM, texts[1].text);

    addPeer(1, 100, 0, 0.01f);
    gpsSol.llh.altCm = INT32_MIN;
    EXPECT_EQ(up + limitM, peerReadoutAltitude());
    texts = drawHud();
    ASSERT_EQ(2u, texts.size());
    EXPECT_EQ(up + limitM, texts[1].text);

    // A normal difference is not changed
    addPeer(1, 100, 0, 50);
    gpsSol.llh.altCm = 0;
    EXPECT_EQ(up + "50M", peerReadoutAltitude());
}

TEST_F(OsdRadarTest, ResetStartsTheHudAgainFromTheFirstString)
{
    addPeer(1, 100, 0, 0);

    char buff[OSD_ELEMENT_BUFFER_LENGTH];
    osdElementParms_t element;

    memset(&element, 0, sizeof(element));
    element.buff = buff;
    element.osdDisplayPort = &displayPort;
    element.drawElement = true;
    element.rendered = true;

    // Draw only the marker, then stop part way through the frame
    osdElementRadarHud(&element);
    EXPECT_FALSE(element.rendered);
    EXPECT_EQ('A', buff[0]);

    // The peer moves while the HUD is hidden, for example during an OSD profile change
    addPeer(1, 0, 100, 0);
    osdResetRadarHud();

    // The next call is the marker of a new frame at the new position, not the old detail line
    element.rendered = true;
    osdElementRadarHud(&element);
    EXPECT_EQ('A', buff[0]);
    EXPECT_GT(element.elemPosX, SCREEN_COLS / 2);
}

TEST_F(OsdRadarTest, HomeStacksClearOfThePeers)
{
    // A peer and home are both straight ahead, 100 m away at our height
    addPeer(1, 100, 0, 0);
    ENABLE_STATE(GPS_FIX_HOME);
    GPS_distanceToHome = 100;

    const std::vector<HudText> texts = drawAllHud();

    ASSERT_EQ(4u, texts.size());
    EXPECT_EQ('A', texts[0].text[0]);
    EXPECT_EQ(SYM_HOMEFLAG, (uint8_t)texts[2].text[0]);
    EXPECT_EQ(SCREEN_ROWS / 2 - 3, texts[2].row);
    expectNoOverlap(texts);
}

TEST_F(OsdRadarTest, HomeCloserThanTheMinimumRangeIsNotDrawn)
{
    ENABLE_STATE(GPS_FIX_HOME);
    GPS_distanceToHome = 2;

    EXPECT_TRUE(drawAllHud().empty());
}

TEST_F(OsdRadarTest, WaypointSkipsWaypointsWithoutAPosition)
{
    addWaypoint(0, WAYPOINT_TYPE_ALT_CHANGE, 0, 0);
    addWaypoint(1, WAYPOINT_TYPE_FLYOVER, 500, 0);

    const std::vector<HudText> texts = drawAllHud();

    ASSERT_EQ(2u, texts.size());
    EXPECT_EQ("WP2", texts[0].text.substr(0, 3));
    EXPECT_EQ("500M", texts[1].text);
}

TEST_F(OsdRadarTest, WaypointMarkerEndsInsideTheRightEdge)
{
    // "WP12" and its arrow are five cells. Parked on column cols - 3 with no side margin, the
    // marker moves left so that it ends on the last column.
    radarConfigMutable()->hudMarginH = 0;
    for (uint8_t i = 0; i < 11; i++) {
        addWaypoint(i, WAYPOINT_TYPE_FLYOVER, 100, 0);
    }
    addWaypoint(11, WAYPOINT_TYPE_FLYOVER, 0, 1000);
    testWpIndex = 11;

    const std::vector<HudText> texts = drawAllHud();

    ASSERT_EQ(2u, texts.size());
    EXPECT_EQ("WP12", texts[0].text.substr(0, 4));
    EXPECT_EQ(SCREEN_COLS, texts[0].col + (int)texts[0].text.size());
    EXPECT_LE(texts[1].col + (int)texts[1].text.size(), SCREEN_COLS);
}

TEST_F(OsdRadarTest, FixedReadoutKeepsItsLetterWithoutAPeer)
{
    char buff[OSD_ELEMENT_BUFFER_LENGTH] = { 0 };
    osdElementParms_t element;

    memset(&element, 0, sizeof(element));
    element.buff = buff;
    element.item = OSD_RADAR_PEER_2;
    osdElementRadarPeerFixed(&element);
    EXPECT_STREQ("B-", buff);

    addPeer(2, 100, 0, 0);
    osdElementRadarPeerFixed(&element);
    EXPECT_EQ('B', buff[1]);
    EXPECT_NE(SYM_HYPHEN, buff[2]);
}

// STUBS

extern "C" {
    uint8_t armingFlags = 0;
    uint16_t flightModeFlags = 0;
    uint8_t stateFlags = 0;

    attitudeEulerAngles_t attitude;
    gpsSolutionData_t gpsSol;
    uint16_t GPS_distanceToHome;
    int16_t GPS_directionToHome;

    int32_t getEstimatedAltitudeCm(void) { return testAltitudeCm; }
    uint8_t osdWpCurrentIndex(uint8_t count) { return (testWpIndex < count) ? testWpIndex : count - 1; }

    timeMs_t millis(void) { return fakeMillis; }

    bool imuIsHeadingValid(void) { return true; }

    // Flat earth: the tests use offsets of a few kilometres from the equator
    void GPS_distance_cm_bearing_cosLat(const gpsLocation_t *from, const gpsLocation_t *to, float cosLat, bool,
                                        uint32_t *pDist, int32_t *pBearing)
    {
        const float dLat = (to->lat - from->lat) * EARTH_ANGLE_TO_CM;
        const float dLon = (to->lon - from->lon) * cosLat * EARTH_ANGLE_TO_CM;
        int32_t bearing = lrintf(atan2f(dLon, dLat) * 18000.0f / (float)M_PI);

        if (bearing < 0) {
            bearing += 36000;
        }
        *pDist = lrintf(sqrtf(dLat * dLat + dLon * dLon));
        *pBearing = bearing;
    }

    // The real ones are in osd_elements.c and osd.c
    uint8_t osdGetDirectionSymbolFromHeading(int heading)
    {
        heading = ((heading % 360) + 360) % 360;
        int direction = (heading * 16 + 180) / 360;
        direction %= 16;
        direction = (16 - direction + 8) % 16;
        return SYM_ARROW_SOUTH + direction;
    }

    float osdGetMetersToSelectedUnit(int32_t meters) { return meters; }
    char osdGetMetersToSelectedUnitSymbol(void) { return 'M'; }

    void osdFormatDistanceString(char *result, int distance, char)
    {
        sprintf(result, "%dM", distance);
    }

    int osdPrintFloat(char *buffer, char leadingSymbol, float value, char *, unsigned, bool, char trailingSymbol)
    {
        int length = 0;

        if (leadingSymbol != SYM_NONE) {
            buffer[length++] = leadingSymbol;
        }
        length += sprintf(&buffer[length], "%ld", lrintf(value));
        if (trailingSymbol != SYM_NONE) {
            buffer[length++] = trailingSymbol;
        }
        buffer[length] = '\0';

        return length;
    }
}
