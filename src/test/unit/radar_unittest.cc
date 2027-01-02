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

#include <stdint.h>
#include <string.h>

extern "C" {
    #include "platform.h"
    #include "common/streambuf.h"
    #include "io/radar.h"
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

/* Builds a FormationFlight / INAV MSP2_COMMON_SET_RADAR_POS payload, little-endian */
static void buildPos(uint8_t *p, uint8_t id, uint8_t state, int32_t lat, int32_t lon, int32_t altCm,
                     uint16_t heading, uint16_t speed, uint8_t lq)
{
    p[0] = id;
    p[1] = state;
    memcpy(&p[2], &lat, 4);
    memcpy(&p[6], &lon, 4);
    memcpy(&p[10], &altCm, 4);
    memcpy(&p[14], &heading, 2);
    memcpy(&p[16], &speed, 2);
    p[18] = lq;
}

class RadarTest : public ::testing::Test {
protected:
    void SetUp() override { radarResetForTest(); }

    // Gives the first len bytes of buf to radarReceivePos() as an MSP payload
    bool receive(unsigned len, timeMs_t nowMs)
    {
        sbuf_t src;
        sbufInit(&src, buf, buf + len);
        return radarReceivePos(&src, nowMs);
    }

    uint8_t buf[RADAR_POS_PAYLOAD_SIZE];
};

TEST_F(RadarTest, DecodesPayloadFields)
{
    buildPos(buf, 2, RADAR_PEER_STATE_ARMED, 473977420, -85452100, 45012, 271, 1234, 3);
    EXPECT_TRUE(receive(sizeof(buf), 1000));

    const radarPeer_t *peer = radarFindPeer(2, 1000);
    ASSERT_NE(nullptr, peer);
    EXPECT_EQ(473977420, peer->llh.lat);
    EXPECT_EQ(-85452100, peer->llh.lon);
    EXPECT_EQ(45012, peer->llh.altCm);
    EXPECT_EQ('B', radarGetPeerLetter(2));
}

TEST_F(RadarTest, RejectsShortPayload)
{
    buildPos(buf, 1, RADAR_PEER_STATE_ARMED, 1, 1, 0, 0, 0, 4);
    EXPECT_FALSE(receive(RADAR_POS_PAYLOAD_SIZE - 1, 1000));
    EXPECT_EQ(nullptr, radarFindPeer(1, 1000));
}

TEST_F(RadarTest, DropsOutOfRangeIdWithoutTouchingOtherSlots)
{
    buildPos(buf, RADAR_MAX_PEERS, RADAR_PEER_STATE_ARMED, 10, 10, 0, 0, 0, 4);
    receive(sizeof(buf), 1000);

    buildPos(buf, RADAR_MAX_PEERS + 1, RADAR_PEER_STATE_ARMED, 99, 99, 0, 0, 0, 4);
    EXPECT_TRUE(receive(sizeof(buf), 1000));
    buildPos(buf, 0, RADAR_PEER_STATE_ARMED, 99, 99, 0, 0, 0, 4);
    EXPECT_TRUE(receive(sizeof(buf), 1000));

    const radarPeer_t *peer = radarFindPeer(RADAR_MAX_PEERS, 1000);
    ASSERT_NE(nullptr, peer);
    EXPECT_EQ(10, peer->llh.lat);
    EXPECT_EQ(nullptr, radarFindPeer(0, 1000));
    EXPECT_EQ(nullptr, radarFindPeer(RADAR_MAX_PEERS + 1, 1000));
}

TEST_F(RadarTest, DropsOutOfRangePositionWithoutTouchingTheSlot)
{
    buildPos(buf, 1, RADAR_PEER_STATE_ARMED, 10, 10, 0, 0, 0, 4);
    receive(sizeof(buf), 1000);

    buildPos(buf, 1, RADAR_PEER_STATE_ARMED, 900000001, 10, 0, 0, 0, 4);
    EXPECT_TRUE(receive(sizeof(buf), 1000));
    buildPos(buf, 1, RADAR_PEER_STATE_ARMED, 10, -1800000001, 0, 0, 0, 4);
    EXPECT_TRUE(receive(sizeof(buf), 1000));
    buildPos(buf, 1, RADAR_PEER_STATE_ARMED, INT32_MIN, INT32_MAX, 0, 0, 0, 4);
    EXPECT_TRUE(receive(sizeof(buf), 1000));

    const radarPeer_t *peer = radarFindPeer(1, 1000);
    ASSERT_NE(nullptr, peer);
    EXPECT_EQ(10, peer->llh.lat);
    EXPECT_EQ(10, peer->llh.lon);

    // the limits themselves are valid positions
    buildPos(buf, 2, RADAR_PEER_STATE_ARMED, -900000000, 1800000000, 0, 0, 0, 4);
    receive(sizeof(buf), 1000);
    peer = radarFindPeer(2, 1000);
    ASSERT_NE(nullptr, peer);
    EXPECT_EQ(-900000000, peer->llh.lat);
    EXPECT_EQ(1800000000, peer->llh.lon);
}

TEST_F(RadarTest, DropsOutOfRangeAltitudeWithoutTouchingTheSlot)
{
    buildPos(buf, 1, RADAR_PEER_STATE_ARMED, 10, 10, 45012, 0, 0, 4);
    receive(sizeof(buf), 1000);

    buildPos(buf, 1, RADAR_PEER_STATE_ARMED, 20, 20, INT32_MIN, 0, 0, 4);
    EXPECT_TRUE(receive(sizeof(buf), 1000));
    buildPos(buf, 1, RADAR_PEER_STATE_ARMED, 20, 20, RADAR_MAX_ALTITUDE_CM + 1, 0, 0, 4);
    EXPECT_TRUE(receive(sizeof(buf), 1000));

    const radarPeer_t *peer = radarFindPeer(1, 1000);
    ASSERT_NE(nullptr, peer);
    EXPECT_EQ(10, peer->llh.lat);
    EXPECT_EQ(45012, peer->llh.altCm);

    // the limits themselves are valid altitudes
    buildPos(buf, 2, RADAR_PEER_STATE_ARMED, 10, 10, -RADAR_MAX_ALTITUDE_CM, 0, 0, 4);
    receive(sizeof(buf), 1000);
    peer = radarFindPeer(2, 1000);
    ASSERT_NE(nullptr, peer);
    EXPECT_EQ(-RADAR_MAX_ALTITUDE_CM, peer->llh.altCm);
}

TEST_F(RadarTest, LostStateWithInvalidPositionStillHidesThePeer)
{
    buildPos(buf, 1, RADAR_PEER_STATE_ARMED, 10, 10, 0, 0, 0, 4);
    receive(sizeof(buf), 1000);
    ASSERT_NE(nullptr, radarFindPeer(1, 1000));

    buildPos(buf, 1, RADAR_PEER_STATE_LOST, 900000001, 10, 0, 0, 0, 4);
    EXPECT_TRUE(receive(sizeof(buf), 2000));
    EXPECT_EQ(nullptr, radarFindPeer(1, 2000));

    // other states with an invalid position are still ignored as a whole
    buildPos(buf, 1, RADAR_PEER_STATE_ARMED, 900000001, 10, 0, 0, 0, 4);
    receive(sizeof(buf), 3000);
    EXPECT_EQ(nullptr, radarFindPeer(1, 3000));

    // the next valid frame shows the peer again
    buildPos(buf, 1, RADAR_PEER_STATE_ARMED, 30, 30, 0, 0, 0, 4);
    receive(sizeof(buf), 4000);
    const radarPeer_t *peer = radarFindPeer(1, 4000);
    ASSERT_NE(nullptr, peer);
    EXPECT_EQ(30, peer->llh.lat);
}

TEST_F(RadarTest, PeerExpiresAfterTimeout)
{
    buildPos(buf, 1, RADAR_PEER_STATE_ARMED, 10, 10, 0, 0, 0, 4);
    receive(sizeof(buf), 1000);

    EXPECT_NE(nullptr, radarFindPeer(1, 1000 + RADAR_PEER_TIMEOUT_MS));
    EXPECT_EQ(nullptr, radarFindPeer(1, 1000 + RADAR_PEER_TIMEOUT_MS + 1));
}

TEST_F(RadarTest, LostStateAndNoPositionAreHidden)
{
    buildPos(buf, 1, RADAR_PEER_STATE_LOST, 10, 10, 0, 0, 0, 4);
    receive(sizeof(buf), 1000);
    EXPECT_EQ(nullptr, radarFindPeer(1, 1000));

    buildPos(buf, 2, RADAR_PEER_STATE_ARMED, 0, 0, 0, 0, 0, 4);
    receive(sizeof(buf), 1000);
    EXPECT_EQ(nullptr, radarFindPeer(2, 1000));
}

TEST_F(RadarTest, NextPeerCyclesHealthyPeersOnly)
{
    EXPECT_EQ(0, radarGetNextPeerId(0, 1000));

    buildPos(buf, 2, RADAR_PEER_STATE_ARMED, 10, 10, 0, 0, 0, 4);
    receive(sizeof(buf), 1000);
    buildPos(buf, 5, RADAR_PEER_STATE_ARMED, 10, 10, 0, 0, 0, 4);
    receive(sizeof(buf), 1000);
    buildPos(buf, 3, RADAR_PEER_STATE_LOST, 10, 10, 0, 0, 0, 4);
    receive(sizeof(buf), 1000);

    EXPECT_EQ(2, radarGetNextPeerId(0, 1000));
    EXPECT_EQ(5, radarGetNextPeerId(2, 1000));
    EXPECT_EQ(2, radarGetNextPeerId(5, 1000));

    // only one left: stays on it
    buildPos(buf, 5, RADAR_PEER_STATE_LOST, 10, 10, 0, 0, 0, 4);
    receive(sizeof(buf), 1000);
    EXPECT_EQ(2, radarGetNextPeerId(2, 1000));
}

// SD canvas 30x16 with INAV defaults: centre (15,8), HUD columns 5..24, rows 3..10
static const radarHudGeometry_t sdGeometry = { 30, 16, 135, 85, 0, 3, 3 };

TEST_F(RadarTest, HudPeerStraightAheadIsAtCentre)
{
    int col, row;
    EXPECT_TRUE(radarHudProject(&col, &row, &sdGeometry, 0, 200, 0, 0));
    EXPECT_EQ(15, col);
    EXPECT_EQ(8, row);
}

TEST_F(RadarTest, HudPeerToTheRightMovesRight)
{
    int col, row;
    // 15 + 15 * sin(30) / sin(67.5) = 23.1
    EXPECT_TRUE(radarHudProject(&col, &row, &sdGeometry, 30, 200, 0, 0));
    EXPECT_EQ(23, col);
    EXPECT_EQ(8, row);
    EXPECT_TRUE(radarHudProject(&col, &row, &sdGeometry, -30, 200, 0, 0));
    EXPECT_EQ(7, col);
}

TEST_F(RadarTest, HudPeerOutsideViewParksAtEdge)
{
    int col, row;
    // inside the camera FOV but beyond the HUD margin
    EXPECT_FALSE(radarHudProject(&col, &row, &sdGeometry, 60, 200, 0, 0));
    EXPECT_EQ(24, col);
    EXPECT_EQ(7, row);
    // behind, to the left
    EXPECT_FALSE(radarHudProject(&col, &row, &sdGeometry, -100, 200, 0, 0));
    EXPECT_EQ(5, col);
    EXPECT_EQ(7, row);
}

TEST_F(RadarTest, HudPeerAboveIsHigherOnScreen)
{
    int col, row;
    // 10 m above at 200 m: 2.9 deg up, 8 * sin(-2.9) / sin(42.5) = -0.6 -> one row up
    EXPECT_TRUE(radarHudProject(&col, &row, &sdGeometry, 0, 200, 10, 0));
    EXPECT_EQ(7, row);
    // 45 deg up is clamped to the top HUD row
    EXPECT_TRUE(radarHudProject(&col, &row, &sdGeometry, 0, 100, 100, 0));
    EXPECT_EQ(3, row);
    // below is lower, clamped to the last HUD row
    EXPECT_TRUE(radarHudProject(&col, &row, &sdGeometry, 0, 100, -100, 0));
    EXPECT_EQ(10, row);
}

TEST_F(RadarTest, HudPitchAndCameraUptilt)
{
    int col, row;
    // nose down 20 deg: a level peer rises on screen, 8 * sin(-20) / sin(42.5) = -4.05
    EXPECT_TRUE(radarHudProject(&col, &row, &sdGeometry, 0, 200, 0, 20));
    EXPECT_EQ(4, row);
    // a camera tilted up 20 deg cancels that pitch
    radarHudGeometry_t tilted = sdGeometry;
    tilted.cameraUptilt = 20;
    EXPECT_TRUE(radarHudProject(&col, &row, &tilted, 0, 200, 0, 20));
    EXPECT_EQ(8, row);
}

TEST_F(RadarTest, HudExtremeVerticalAngleStaysOnTheEdge)
{
    int col, row;
    // 567 m above at 100 m is 80 deg up; nose down 60 and camera tilted down 40 make the
    // vertical error -180 deg. The marker stays on the top HUD row, not back at the centre.
    radarHudGeometry_t tilted = sdGeometry;
    tilted.cameraUptilt = -40;
    EXPECT_TRUE(radarHudProject(&col, &row, &tilted, 0, 100, 567, 60));
    EXPECT_EQ(15, col);
    EXPECT_EQ(3, row);
    // the same the other way: on the last HUD row
    tilted.cameraUptilt = 40;
    EXPECT_TRUE(radarHudProject(&col, &row, &tilted, 0, 100, -567, -60));
    EXPECT_EQ(15, col);
    EXPECT_EQ(10, row);
}

TEST_F(RadarTest, HudScalesToHdCanvas)
{
    const radarHudGeometry_t hd = { 53, 20, 135, 85, 0, 3, 3 };
    int col, row;
    // 26 + 26 * sin(30) / sin(67.5) = 40.1
    EXPECT_TRUE(radarHudProject(&col, &row, &hd, 30, 200, 0, 0));
    EXPECT_EQ(40, col);
    EXPECT_EQ(10, row);
}

TEST_F(RadarTest, SurvivesMillisWrap)
{
    buildPos(buf, 1, RADAR_PEER_STATE_ARMED, 10, 10, 0, 0, 0, 4);
    receive(sizeof(buf), 0xFFFFFF00);
    EXPECT_NE(nullptr, radarFindPeer(1, 0x00000100));
}
