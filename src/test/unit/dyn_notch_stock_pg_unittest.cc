/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that they will be
 * useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

// Built WITHOUT USE_DYN_NOTCH_CUSTOM, i.e. the stock layout of dynNotchConfig_t:
// going back to stock firmware after saving with the custom build must not reset the config.

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

extern "C" {
    #include "platform.h"
    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "pg/dyn_notch.h"
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

#include "dyn_notch_eeprom_test_helpers.h"

TEST(DynNotchStockPgTest, StockLayout)
{
    EXPECT_EQ(8u, sizeof(dynNotchConfig_t));
    EXPECT_EQ(1, pgVersion(pgFind(PG_DYN_NOTCH_CONFIG)));
}

// Record as saved by the custom build: 8 stock bytes + custom fields (26 bytes total, version 1).
TEST(DynNotchStockPgTest, DowngradeFromCustomBuildNoReset)
{
    uint8_t payload[26];
    memset(payload, 0x77, sizeof(payload));          // custom tail: stock must ignore it
    const uint16_t minHz = 150, maxHz = 450, q = 500;
    memcpy(&payload[0], &minHz, 2);
    memcpy(&payload[2], &maxHz, 2);
    memcpy(&payload[4], &q, 2);
    payload[6] = 2;

    EepromImage img;
    img.addRecord(PG_DYN_NOTCH_CONFIG, 1, payload, sizeof(payload));
    img.finish();

    EXPECT_TRUE(isEEPROMStructureValid());
    EXPECT_TRUE(loadEEPROM());
    EXPECT_EQ(150, dynNotchConfig()->dyn_notch_min_hz);
    EXPECT_EQ(450, dynNotchConfig()->dyn_notch_max_hz);
    EXPECT_EQ(500, dynNotchConfig()->dyn_notch_q);
    EXPECT_EQ(2,   dynNotchConfig()->dyn_notch_count);
}
