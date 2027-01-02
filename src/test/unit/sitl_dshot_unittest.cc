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

#include "gtest/gtest.h"

extern "C" {
#include "sitl_dshot.h"
}

TEST(SitlDshotUnittest, ElectricalPeriod)
{
    EXPECT_EQ(0xfff, sitlDshotPeriod(0));
    EXPECT_EQ(0xfff, sitlDshotPeriod(70000));
    EXPECT_EQ((7 << 9) | 468, sitlDshotPeriod(60000));
    EXPECT_EQ((1 << 9) | 500, sitlDshotPeriod(1000));
    EXPECT_EQ((1 << 9) | 256, sitlDshotPeriod(511.5f));
    EXPECT_EQ(511, sitlDshotPeriod(511));
    EXPECT_EQ(10, sitlDshotPeriod(10));
}

TEST(SitlDshotUnittest, InvalidElectricalPeriod)
{
    EXPECT_EQ(0, sitlDshotPeriod(NAN));
    EXPECT_EQ(0, sitlDshotPeriod(INFINITY));
    EXPECT_EQ(0, sitlDshotPeriod(-1));
    EXPECT_EQ(0, sitlDshotPeriod(9));
}

TEST(SitlDshotUnittest, KeepsMotorOrderAndDistinguishesMissingPackets)
{
    const float mixed[] = { 500, NAN, 1000, 0 };
    const float invalid[] = { NAN, NAN, NAN, NAN };

    sitlDshotSample_t sample = {};
    sitlDshotReceive(&sample, mixed, sizeof(mixed), false);
    EXPECT_TRUE(sample.pending);
    EXPECT_EQ(4, sample.motorCount);
    EXPECT_FALSE(sample.reset);
    EXPECT_EQ(500, sample.period[0]);
    EXPECT_EQ(0, sample.period[1]);
    EXPECT_EQ((1 << 9) | 500, sample.period[2]);
    EXPECT_EQ(0xfff, sample.period[3]);

    sitlDshotReceive(&sample, nullptr, 0, false);
    EXPECT_EQ(0, sample.motorCount);
    sitlDshotReceive(&sample, invalid, sizeof(invalid), false);
    EXPECT_EQ(4, sample.motorCount);
    EXPECT_TRUE(sample.reset);
    EXPECT_EQ(0, sample.period[3]);
}

TEST(SitlDshotUnittest, EightMotorPacketRequiresCompleteExtension)
{
    sitlDshotSample_t sample = {};
    const float periods[] = { 100, 110, 120, 130, 140, 150, 160, 170 };
    sitlDshotReceive(&sample, periods, sizeof(periods), false);
    ASSERT_EQ(8, sample.motorCount);
    for (unsigned i = 0; i < sample.motorCount; i++) {
        EXPECT_EQ(100 + 10 * i, sample.period[i]);
    }

    ASSERT_FALSE(sample.reset);
    for (int bytes : { -8, 15, 17, 24, 31, 33 }) {
        auto invalid = sample;
        sitlDshotReceive(&invalid, periods, bytes, false);
        EXPECT_EQ(0, invalid.motorCount);
        EXPECT_TRUE(invalid.reset);
    }
}

TEST(SitlDshotUnittest, ReconnectSurvivesNewerPacketsBeforeDecode)
{
    sitlDshotSample_t sample = {};
    const float first[] = { 500, 500, 500, 500 };
    const float next[] = { NAN, 500, 500, 500 };
    sitlDshotReceive(&sample, first, sizeof(first), true);
    sitlDshotReceive(&sample, next, sizeof(next), false);
    EXPECT_TRUE(sample.reset);
    EXPECT_EQ(0, sample.period[0]);
}

TEST(SitlDshotUnittest, Throttle)
{
    bool reversed = false;

    EXPECT_FLOAT_EQ(0.0f, sitlDshotMotorSpeed(DSHOT_CMD_MOTOR_STOP, false, &reversed));
    EXPECT_FLOAT_EQ(0.0f, sitlDshotMotorSpeed(DSHOT_MIN_THROTTLE, false, &reversed));
    EXPECT_NEAR(0.5f, sitlDshotMotorSpeed(DSHOT_MIN_THROTTLE + DSHOT_RANGE / 2, false, &reversed), 0.001f);
    EXPECT_FLOAT_EQ(1.0f, sitlDshotMotorSpeed(DSHOT_MAX_THROTTLE, false, &reversed));
    EXPECT_FALSE(reversed);
}

TEST(SitlDshotUnittest, SpinDirectionCommands)
{
    bool reversed = false;

    EXPECT_FLOAT_EQ(0.0f, sitlDshotMotorSpeed(DSHOT_CMD_SPIN_DIRECTION_REVERSED, false, &reversed));
    EXPECT_TRUE(reversed);
    EXPECT_FLOAT_EQ(-1.0f, sitlDshotMotorSpeed(DSHOT_MAX_THROTTLE, false, &reversed));

    sitlDshotMotorSpeed(DSHOT_CMD_BEACON1, false, &reversed);
    EXPECT_TRUE(reversed);

    EXPECT_FLOAT_EQ(0.0f, sitlDshotMotorSpeed(DSHOT_CMD_SPIN_DIRECTION_NORMAL, false, &reversed));
    EXPECT_FALSE(reversed);
    EXPECT_FLOAT_EQ(1.0f, sitlDshotMotorSpeed(DSHOT_MAX_THROTTLE, false, &reversed));
}

TEST(SitlDshotUnittest, Throttle3D)
{
    bool reversed = false;

    EXPECT_FLOAT_EQ(0.0f, sitlDshotMotorSpeed(DSHOT_CMD_MOTOR_STOP, true, &reversed));
    EXPECT_FLOAT_EQ(-1.0f, sitlDshotMotorSpeed(DSHOT_3D_FORWARD_MIN_THROTTLE - 1, true, &reversed));
    EXPECT_FLOAT_EQ(0.0f, sitlDshotMotorSpeed(DSHOT_3D_FORWARD_MIN_THROTTLE, true, &reversed));
    EXPECT_FLOAT_EQ(1.0f, sitlDshotMotorSpeed(DSHOT_MAX_THROTTLE, true, &reversed));
}
