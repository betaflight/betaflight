/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Betaflight. If not, see <http://www.gnu.org/licenses/>.
 */

#include <cstring>
#include <vector>

extern "C" {
#include "platform.h"
#include "drivers/serial.h"
#include "fc/runtime_config.h"
#include "io/gps.h"
#include "pg/gps.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"

PG_REGISTER(gpsConfig_t, gpsConfig, PG_GPS_CONFIG, 0);

void serialWrite(serialPort_t *, uint8_t) {}
}

#include "gtest/gtest.h"

static void writeU32(std::vector<uint8_t>& payload, size_t offset, uint32_t value)
{
    for (unsigned i = 0; i < 4; i++) {
        payload[offset + i] = value >> (8 * i);
    }
}

static std::vector<uint8_t> navPvt(uint32_t time, int32_t longitude)
{
    std::vector<uint8_t> payload(92, 0);
    writeU32(payload, 0, time);
    payload[4] = 2026 & 0xff;
    payload[5] = 2026 >> 8;
    payload[6] = 11;
    payload[7] = 29;
    payload[11] = 3; // Valid UTC date and time.
    payload[20] = 3; // 3D fix.
    payload[21] = 1; // Valid fix.
    payload[23] = 12;
    writeU32(payload, 24, longitude);
    writeU32(payload, 28, 510000000);
    writeU32(payload, 36, 12340);
    writeU32(payload, 60, 1250);
    payload[76] = 100;
    return payload;
}

static bool feedNavPvt(const std::vector<uint8_t>& payload, bool validChecksum = true)
{
    std::vector<uint8_t> frame = {0xb5, 0x62, 0x01, 0x07,
        static_cast<uint8_t>(payload.size()), static_cast<uint8_t>(payload.size() >> 8)};
    frame.insert(frame.end(), payload.begin(), payload.end());
    uint8_t checksumA = 0;
    uint8_t checksumB = 0;
    for (size_t i = 2; i < frame.size(); i++) {
        checksumA += frame[i];
        checksumB += checksumA;
    }
    frame.push_back(checksumA);
    frame.push_back(validChecksum ? checksumB : checksumB ^ 1);
    bool newSolution = false;
    for (const uint8_t byte : frame) {
        newSolution = gpsNewFrame(byte) || newSolution;
    }
    return newSolution;
}

class GpsUbxNavPvtTest : public ::testing::TestWithParam<size_t> {
protected:
    void SetUp() override
    {
        gpsConfigMutable()->provider = GPS_UBLOX;
        std::memset(&gpsSol, 0, sizeof(gpsSol));
        std::memset(&gpsData, 0, sizeof(gpsData));
        stateFlags = 0;
        ASSERT_TRUE(feedNavPvt(navPvt(1000, 70000000)));
    }
};

TEST_P(GpsUbxNavPvtTest, RejectsIncompletePayloadWithoutPublishingStaleSolution)
{
    const auto savedSolution = gpsSol;
    const auto savedTimestamp = gpsData.lastNavSolTs;
    const auto savedFlags = stateFlags;
    auto truncated = navPvt(2000, 90000000);
    truncated[21] = 0;
    truncated.resize(GetParam());

    EXPECT_FALSE(feedNavPvt(truncated));
    EXPECT_EQ(0, std::memcmp(&savedSolution, &gpsSol, sizeof(gpsSol)));
    EXPECT_EQ(savedTimestamp, gpsData.lastNavSolTs);
    EXPECT_EQ(savedFlags, stateFlags);

    // Rejection must not prevent decoding the next complete frame.
    EXPECT_TRUE(feedNavPvt(navPvt(3000, 110000000)));
    EXPECT_EQ(3000u, gpsSol.time);
    EXPECT_EQ(110000000, gpsSol.llh.lon);
}

INSTANTIATE_TEST_SUITE_P(PayloadLengths, GpsUbxNavPvtTest,
    ::testing::Values(0u, 1u, 20u, 24u, 60u, 77u, 78u, 83u));

TEST_F(GpsUbxNavPvtTest, AcceptsLegacyAndCurrentPayloads)
{
    for (const size_t length : {84u, 92u}) {
        auto payload = navPvt(4000, 130000000);
        payload.resize(length);
        ASSERT_TRUE(feedNavPvt(payload));
        EXPECT_EQ(4000u, gpsSol.time);
        EXPECT_EQ(130000000, gpsSol.llh.lon);
        EXPECT_EQ(510000000, gpsSol.llh.lat);
        EXPECT_EQ(1234, gpsSol.llh.altCm);
        EXPECT_EQ(125, gpsSol.groundSpeed);
        EXPECT_EQ(12, gpsSol.numSat);
        EXPECT_TRUE(STATE(GPS_FIX));
    }
}

TEST_F(GpsUbxNavPvtTest, RejectsBadChecksum)
{
    const auto savedSolution = gpsSol;
    EXPECT_FALSE(feedNavPvt(navPvt(5000, 150000000), false));
    EXPECT_EQ(0, std::memcmp(&savedSolution, &gpsSol, sizeof(gpsSol)));
}
