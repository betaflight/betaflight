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
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <cmath>

#include "unittest_macros.h"
#include "gtest/gtest.h"

extern "C" {
#include "sitl_attitude.h"
}

namespace {

struct Quat { double w, x, y, z; };

Quat mul(const Quat &a, const Quat &b)
{
    return {
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    };
}

Quat aboutX(double angle) { return { cos(angle / 2), sin(angle / 2), 0, 0 }; }
Quat aboutY(double angle) { return { cos(angle / 2), 0, sin(angle / 2), 0 }; }
Quat aboutZ(double angle) { return { cos(angle / 2), 0, 0, sin(angle / 2) }; }

// The quaternion the BetaflightPlugin sends for the FLU-body to ENU-world attitude m
Quat fromPlugin(const Quat &m)
{
    return mul(mul(aboutX(M_PI), m), aboutX(M_PI));
}

struct Euler { double roll, pitch, yaw; }; // degrees, Betaflight NWU conventions

Euler toEuler(const float att[4])
{
    const double w = att[0], x = att[1], y = att[2], z = att[3];
    const double rad2deg = 180.0 / M_PI;
    return {
        atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)) * rad2deg,
        asin(2 * (w * y - z * x)) * rad2deg,
        atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)) * rad2deg,
    };
}

Euler betaflightAttitude(const Quat &m)
{
    const Quat q = fromPlugin(m);
    const double qPlugin[4] = { q.w, q.x, q.y, q.z };
    float att[4];
    sitlGazeboAttitudeQuat(qPlugin, att);
    return toEuler(att);
}

} // namespace

// These checks use the yaw angle of the quaternion, which is counter-clockwise
// from North. Betaflight's reported heading (attitude.values.yaw) is the negative
// of that angle, so it is clockwise. In ENU, a craft whose nose points East has
// the identity attitude, so the quaternion yaw must be -90 (heading 90), not +90.
TEST(SitlAttitudeUnittest, HeadingFollowsTheCompass)
{
    EXPECT_NEAR(betaflightAttitude(aboutZ(0)).yaw,            -90.0, 1e-4);  // East
    EXPECT_NEAR(betaflightAttitude(aboutZ(M_PI / 2)).yaw,       0.0, 1e-4);  // North
    EXPECT_NEAR(betaflightAttitude(aboutZ(M_PI)).yaw,          90.0, 1e-4);  // West
    EXPECT_NEAR(fabs(betaflightAttitude(aboutZ(-M_PI / 2)).yaw), 180.0, 1e-4);  // South, +-180
}

TEST(SitlAttitudeUnittest, LevelReadsLevel)
{
    const Euler e = betaflightAttitude(aboutZ(M_PI / 2));
    EXPECT_NEAR(e.roll, 0.0, 1e-4);
    EXPECT_NEAR(e.pitch, 0.0, 1e-4);
}

// A roll about the body's forward axis keeps its sign and leaves the heading alone.
TEST(SitlAttitudeUnittest, RollKeepsHeading)
{
    const Euler e = betaflightAttitude(mul(aboutZ(M_PI / 2), aboutX(M_PI / 6)));
    EXPECT_NEAR(e.roll, 30.0, 1e-4);
    EXPECT_NEAR(e.pitch, 0.0, 1e-4);
    EXPECT_NEAR(e.yaw, 0.0, 1e-4);
}

// The legacy bridges send FRD body to NED world: a heading of East is +90 about Z
// (down) and nose up is a positive turn about Y (right). In NWU both change sign.
TEST(SitlAttitudeUnittest, LegacyBridgeTurnsToNwu)
{
    const Quat m = mul(mul(aboutZ(M_PI / 2), aboutY(M_PI / 9)), aboutX(M_PI / 6));
    const double qSim[4] = { m.w, m.x, m.y, m.z };
    float att[4];
    sitlLegacyAttitudeQuat(qSim, att);
    const Euler e = toEuler(att);
    EXPECT_NEAR(e.roll, 30.0, 1e-4);
    EXPECT_NEAR(e.pitch, -20.0, 1e-4);
    EXPECT_NEAR(e.yaw, -90.0, 1e-4);
}
