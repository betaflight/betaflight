/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option)
 * any later version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software. If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "gtest/gtest.h"

extern "C" {
    #include "platform.h"

    #include "config/config.h"

    #include "drivers/time.h"

    #include "fc/dispatch.h"
    #include "fc/runtime_config.h"
    #include "fc/stats.h"

    #include "io/beeper.h"
    #include "io/gps.h"

    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "pg/stats.h"

    #include "sensors/battery.h"
    #include "sensors/gyro.h"

    PG_REGISTER(batteryConfig_t, batteryConfig, PG_BATTERY_CONFIG, 0);

    uint8_t armingFlags = 0;
    gyro_t gyro;
    uint32_t GPS_distanceFlownInCm = 0;

    static timeMs_t fakeMillis = 0;
    static timeUs_t fakeMicros = 0;
    static int32_t fakeMahDrawn = 0;
    static bool fakeConfigDirty = false;
    static int writeEepromCount = 0;

    timeMs_t millis(void)
    {
        return fakeMillis;
    }

    timeUs_t micros(void)
    {
        return fakeMicros;
    }

    int32_t getMAhDrawn(void)
    {
        return fakeMahDrawn;
    }

    bool isConfigDirty(void)
    {
        return fakeConfigDirty;
    }

    void writeEEPROM(void)
    {
        writeEepromCount++;
    }

    void beeper(beeperMode_e mode)
    {
        (void)mode;
    }
}

static void runDispatch(void)
{
    fakeMicros += 600000;
    dispatchProcess(fakeMicros);
}

class StatsTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        // Clear a save that a previous test left pending.
        fakeConfigDirty = false;
        armingFlags = 0;
        memset(&gyro, 0, sizeof(gyro));
        runDispatch();

        memset(statsConfigMutable(), 0, sizeof(statsConfig_t));
        statsConfigMutable()->stats_min_armed_time_s = STATS_OFF;
        memset(batteryConfigMutable(), 0, sizeof(batteryConfig_t));
        fakeMillis = 0;
        fakeMahDrawn = 0;
        fakeConfigDirty = false;
        writeEepromCount = 0;
        GPS_distanceFlownInCm = 0;
        statsInit();
        statsOnArm();
    }
};

TEST_F(StatsTest, BatteryContinueSavesMahWhenStatsOff)
{
    batteryConfigMutable()->isBatteryContinueEnabled = true;
    fakeMahDrawn = 250;

    statsOnDisarm();
    EXPECT_EQ(250u, statsConfig()->stats_mah_used);
    runDispatch();

    EXPECT_EQ(1, writeEepromCount);
}

TEST_F(StatsTest, BatteryContinueOffDoesNotWrite)
{
    batteryConfigMutable()->isBatteryContinueEnabled = false;
    fakeMahDrawn = 250;

    statsOnDisarm();
    runDispatch();

    EXPECT_EQ(0u, statsConfig()->stats_mah_used);
    EXPECT_EQ(0, writeEepromCount);
}

TEST_F(StatsTest, UnchangedMahDoesNotWrite)
{
    batteryConfigMutable()->isBatteryContinueEnabled = true;
    statsConfigMutable()->stats_mah_used = 250;
    fakeMahDrawn = 250;

    statsOnDisarm();
    runDispatch();

    EXPECT_EQ(0, writeEepromCount);
}

TEST_F(StatsTest, DirtyConfigSaveRunsAtNextDisarm)
{
    batteryConfigMutable()->isBatteryContinueEnabled = true;
    fakeMahDrawn = 250;
    fakeConfigDirty = true;

    statsOnDisarm();
    runDispatch();
    EXPECT_EQ(0, writeEepromCount);

    fakeConfigDirty = false;
    statsOnDisarm();
    runDispatch();

    EXPECT_EQ(250u, statsConfig()->stats_mah_used);
    EXPECT_EQ(1, writeEepromCount);
}

TEST_F(StatsTest, NegativeMahStoresZero)
{
    batteryConfigMutable()->isBatteryContinueEnabled = true;
    statsConfigMutable()->stats_mah_used = 250;
    fakeMahDrawn = -1;

    statsOnDisarm();
    runDispatch();

    EXPECT_EQ(0u, statsConfig()->stats_mah_used);
    EXPECT_EQ(1, writeEepromCount);
}
