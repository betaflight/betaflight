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

// Persistence of the Custom Dynamic Notch settings, built WITH USE_DYN_NOTCH_CUSTOM.
// Uses the real loadEEPROM() / isEEPROMStructureValid() / writeConfigToEEPROM().
// init.c resets the whole configuration when either of the first two fails,
// so every "no reset" case below asserts both.

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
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

// Stock layout of dynNotchConfig_t (PG 554, version 1)
typedef struct {
    uint16_t min_hz;
    uint16_t max_hz;
    uint16_t q;
    uint8_t  count;
} stockDynNotchConfig_t;

static stockDynNotchConfig_t stockPayload(uint16_t minHz, uint16_t maxHz, uint16_t q, uint8_t count)
{
    stockDynNotchConfig_t s;
    memset(&s, 0xA5, sizeof(s));    // padding byte holds garbage on purpose
    s.min_hz = minHz;
    s.max_hz = maxHz;
    s.q = q;
    s.count = count;
    return s;
}

static void expectCustomDefaults(void)
{
    EXPECT_EQ(DYN_NOTCH_MODE_STANDARD, dynNotchConfig()->dyn_notch_mode);
    EXPECT_EQ(100, dynNotchConfig()->dyn_notch_group[0].min_hz);
    EXPECT_EQ(600, dynNotchConfig()->dyn_notch_group[0].max_hz);
    EXPECT_EQ(300, dynNotchConfig()->dyn_notch_group[0].q);
    EXPECT_EQ(3,   dynNotchConfig()->dyn_notch_group[0].count);
    EXPECT_EQ(201, dynNotchConfig()->dyn_notch_group[1].min_hz);
    EXPECT_EQ(500, dynNotchConfig()->dyn_notch_group[1].max_hz);
    EXPECT_EQ(500, dynNotchConfig()->dyn_notch_group[1].q);
    EXPECT_EQ(0,   dynNotchConfig()->dyn_notch_group[1].count);
}

TEST(DynNotchCustomPgTest, StockPartOfLayoutUnchanged)
{
    EXPECT_EQ(sizeof(stockDynNotchConfig_t), 8u);
    EXPECT_EQ(0u, offsetof(dynNotchConfig_t, dyn_notch_min_hz));
    EXPECT_EQ(2u, offsetof(dynNotchConfig_t, dyn_notch_max_hz));
    EXPECT_EQ(4u, offsetof(dynNotchConfig_t, dyn_notch_q));
    EXPECT_EQ(6u, offsetof(dynNotchConfig_t, dyn_notch_count));
    // new fields start after the 8 stock bytes (offset 7 is the stock padding byte)
    EXPECT_EQ(8u, offsetof(dynNotchConfig_t, dyn_notch_mode));
    EXPECT_GE(offsetof(dynNotchConfig_t, dyn_notch_group), 9u);

    const pgRegistry_t *reg = pgFind(PG_DYN_NOTCH_CONFIG);
    ASSERT_NE(nullptr, reg);
    EXPECT_EQ(554, PG_DYN_NOTCH_CONFIG);
    EXPECT_EQ(1, pgVersion(reg));   // version must stay 1, or every stock config is reset
}

TEST(DynNotchCustomPgTest, Defaults)
{
    pgResetAll();
    EXPECT_EQ(100, dynNotchConfig()->dyn_notch_min_hz);
    EXPECT_EQ(600, dynNotchConfig()->dyn_notch_max_hz);
    EXPECT_EQ(300, dynNotchConfig()->dyn_notch_q);
    EXPECT_EQ(3,   dynNotchConfig()->dyn_notch_count);
    expectCustomDefaults();
}

// The bug found on the bench: a registered PG with no stored record makes
// loadEEPROM() fail, and init.c resets everything. Kept as a guard.
TEST(DynNotchCustomPgTest, MissingRecordMakesLoadFail)
{
    EepromImage img;
    img.finish();   // no records at all
    EXPECT_TRUE(isEEPROMStructureValid());
    EXPECT_FALSE(loadEEPROM());
}

// Upgrade from stock firmware: 8-byte record, version 1.
TEST(DynNotchCustomPgTest, UpgradeFromStockNoReset)
{
    const stockDynNotchConfig_t s = stockPayload(150, 450, 500, 2);
    EepromImage img;
    img.addRecord(PG_DYN_NOTCH_CONFIG, 1, &s, sizeof(s));
    img.finish();

    EXPECT_TRUE(isEEPROMVersionValid());
    EXPECT_TRUE(isEEPROMStructureValid());
    EXPECT_TRUE(loadEEPROM());

    EXPECT_EQ(150, dynNotchConfig()->dyn_notch_min_hz);
    EXPECT_EQ(450, dynNotchConfig()->dyn_notch_max_hz);
    EXPECT_EQ(500, dynNotchConfig()->dyn_notch_q);
    EXPECT_EQ(2,   dynNotchConfig()->dyn_notch_count);
    expectCustomDefaults();
}

// The bench FC today: EEPROM saved by the step-1 build, which had PG 569.
// Records of unknown PGs are skipped by loadEEPROM().
TEST(DynNotchCustomPgTest, UpgradeFromStep1BuildNoReset)
{
    const stockDynNotchConfig_t s = stockPayload(90, 450, 400, 3);
    const uint8_t step1Custom[18] = { 0 };   // old PG 569 payload, content irrelevant
    EepromImage img;
    img.addRecord(PG_DYN_NOTCH_CONFIG, 1, &s, sizeof(s));
    img.addRecord(569, 0, step1Custom, sizeof(step1Custom));
    img.finish();

    EXPECT_TRUE(isEEPROMStructureValid());
    EXPECT_TRUE(loadEEPROM());
    EXPECT_EQ(90,  dynNotchConfig()->dyn_notch_min_hz);
    EXPECT_EQ(450, dynNotchConfig()->dyn_notch_max_hz);
    EXPECT_EQ(400, dynNotchConfig()->dyn_notch_q);
    expectCustomDefaults();
}

// save + reboot with the real writer.
TEST(DynNotchCustomPgTest, CustomSurvivesSaveAndReboot)
{
    pgResetAll();
    dynNotchConfig_t *c = dynNotchConfigMutable();
    c->dyn_notch_min_hz = 90;
    c->dyn_notch_mode = DYN_NOTCH_MODE_CUSTOM;
    c->dyn_notch_group[0] = { .min_hz = 100, .max_hz = 200, .q = 400, .count = 2 };
    c->dyn_notch_group[1] = { .min_hz = 201, .max_hz = 500, .q = 500, .count = 2 };

    memset(eepromTestData, 0xFF, sizeof(eepromTestData));
    dynNotchTestFailureModeCalled = false;
    writeConfigToEEPROM();
    EXPECT_FALSE(dynNotchTestFailureModeCalled);

    memset(dynNotchConfigMutable(), 0x5A, sizeof(dynNotchConfig_t));   // "reboot"
    EXPECT_TRUE(isEEPROMStructureValid());
    EXPECT_TRUE(loadEEPROM());

    EXPECT_EQ(90, dynNotchConfig()->dyn_notch_min_hz);
    EXPECT_EQ(DYN_NOTCH_MODE_CUSTOM, dynNotchConfig()->dyn_notch_mode);
    EXPECT_EQ(100, dynNotchConfig()->dyn_notch_group[0].min_hz);
    EXPECT_EQ(200, dynNotchConfig()->dyn_notch_group[0].max_hz);
    EXPECT_EQ(400, dynNotchConfig()->dyn_notch_group[0].q);
    EXPECT_EQ(2,   dynNotchConfig()->dyn_notch_group[0].count);
    EXPECT_EQ(201, dynNotchConfig()->dyn_notch_group[1].min_hz);
    EXPECT_EQ(500, dynNotchConfig()->dyn_notch_group[1].max_hz);
    EXPECT_EQ(500, dynNotchConfig()->dyn_notch_group[1].q);
    EXPECT_EQ(2,   dynNotchConfig()->dyn_notch_group[1].count);
}

// The record this build writes starts with the 8 stock bytes, which is what stock reads back.
TEST(DynNotchCustomPgTest, SavedRecordStartsWithStockBytes)
{
    pgResetAll();
    dynNotchConfigMutable()->dyn_notch_min_hz = 150;
    dynNotchConfigMutable()->dyn_notch_count = 2;
    dynNotchConfigMutable()->dyn_notch_mode = DYN_NOTCH_MODE_CUSTOM;
    writeConfigToEEPROM();

    // first record follows the 2-byte header
    const uint8_t *rec = &eepromTestData[2];
    const uint16_t size = rec[0] | (rec[1] << 8);
    const uint16_t pgn = rec[2] | (rec[3] << 8);
    EXPECT_EQ(PG_DYN_NOTCH_CONFIG, pgn);
    EXPECT_EQ(1, rec[4]);
    EXPECT_EQ(6 + sizeof(dynNotchConfig_t), size);

    stockDynNotchConfig_t asStock;
    memcpy(&asStock, &rec[6], 7);
    EXPECT_EQ(150, asStock.min_hz);
    EXPECT_EQ(600, asStock.max_hz);
    EXPECT_EQ(300, asStock.q);
    EXPECT_EQ(2,   asStock.count);
}
