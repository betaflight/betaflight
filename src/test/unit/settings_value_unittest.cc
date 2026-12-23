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

    #include "pg/pg.h"
    #include "pg/pg_ids.h"

    #include "cli/settings_value.h"

    typedef struct testConfig_s {
        uint8_t u8;
        int8_t i8;
        uint16_t u16;
        int16_t i16;
        uint32_t u32;
        int32_t i32;
        uint8_t mode;
        uint8_t flags;
        int8_t list[3];
    } testConfig_t;

    PG_DECLARE(testConfig_t, testConfig);
    PG_REGISTER(testConfig_t, testConfig, PG_RESERVED_FOR_TESTING_1, 0);

    static const char * const lookupMode[] = { "OFF", NULL, "ON" };

    const lookupTableEntry_t lookupTables[] = {
        { lookupMode, ARRAYLEN(lookupMode) },
    };

    const clivalue_t valueTable[] = {
        { .name = "u8_setting", .type = VAR_UINT8  | MODE_DIRECT | MASTER_VALUE, .config = { .minmaxUnsigned = { 10, 200 } }, .pgn = PG_RESERVED_FOR_TESTING_1, .offset = offsetof(testConfig_t, u8) },
        { .name = "i8_setting", .type = VAR_INT8   | MODE_DIRECT | MASTER_VALUE, .config = { .minmax = { -50, 50 } }, .pgn = PG_RESERVED_FOR_TESTING_1, .offset = offsetof(testConfig_t, i8) },
        { .name = "u16_setting", .type = VAR_UINT16 | MODE_DIRECT | MASTER_VALUE, .config = { .minmaxUnsigned = { 0, 60000 } }, .pgn = PG_RESERVED_FOR_TESTING_1, .offset = offsetof(testConfig_t, u16) },
        { .name = "i16_setting", .type = VAR_INT16  | MODE_DIRECT | MASTER_VALUE, .config = { .minmax = { -1000, 1000 } }, .pgn = PG_RESERVED_FOR_TESTING_1, .offset = offsetof(testConfig_t, i16) },
        { .name = "u32_setting", .type = VAR_UINT32 | MODE_DIRECT | MASTER_VALUE, .config = { .u32Max = UINT32_MAX }, .pgn = PG_RESERVED_FOR_TESTING_1, .offset = offsetof(testConfig_t, u32) },
        { .name = "i32_setting", .type = VAR_INT32  | MODE_DIRECT | MASTER_VALUE, .config = { .d32Max = 1000000 }, .pgn = PG_RESERVED_FOR_TESTING_1, .offset = offsetof(testConfig_t, i32) },
        { .name = "mode_setting", .type = VAR_UINT8  | MODE_LOOKUP | MASTER_VALUE, .config = { .lookup = { (lookupTableIndex_e)0 } }, .pgn = PG_RESERVED_FOR_TESTING_1, .offset = offsetof(testConfig_t, mode) },
        { .name = "flag_setting", .type = VAR_UINT8  | MODE_BITSET | MASTER_VALUE, .config = { .bitpos = 2 }, .pgn = PG_RESERVED_FOR_TESTING_1, .offset = offsetof(testConfig_t, flags) },
        { .name = "list_setting", .type = VAR_INT8   | MODE_ARRAY  | MASTER_VALUE, .config = { .array = { .length = 3 } }, .pgn = PG_RESERVED_FOR_TESTING_1, .offset = offsetof(testConfig_t, list) },
        { .name = "profile_setting", .type = VAR_UINT8  | MODE_DIRECT | PROFILE_VALUE, .config = { .minmaxUnsigned = { 0, 100 } }, .pgn = PG_RESERVED_FOR_TESTING_1, .offset = offsetof(testConfig_t, u8) },
    };
    const uint16_t valueTableEntryCount = ARRAYLEN(valueTable);
}

#include "gtest/gtest.h"

class SettingValueTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        memset(testConfigMutable(), 0, sizeof(testConfig_t));
    }

    const clivalue_t *find(const char *name)
    {
        const clivalue_t *var = settingFind(name);
        EXPECT_NE(var, nullptr) << name;
        return var;
    }

    int64_t get(const char *name)
    {
        int64_t value = -12345;
        EXPECT_TRUE(settingGetValue(find(name), &value)) << name;
        return value;
    }
};

TEST_F(SettingValueTest, FindMatchesTheWholeNameInAnyCase)
{
    EXPECT_EQ(settingFind("U8_Setting"), &valueTable[0]);
    EXPECT_EQ(settingFind("u8_set"), nullptr);
    EXPECT_EQ(settingFind("u8_setting_x"), nullptr);
}

TEST_F(SettingValueTest, OnlyMasterDirectLookupAndBitsetValuesAreNumeric)
{
    EXPECT_TRUE(settingIsNumeric(find("u8_setting")));
    EXPECT_TRUE(settingIsNumeric(find("mode_setting")));
    EXPECT_TRUE(settingIsNumeric(find("flag_setting")));
    EXPECT_FALSE(settingIsNumeric(find("list_setting")));
    EXPECT_FALSE(settingIsNumeric(find("profile_setting")));

    int64_t value;
    EXPECT_FALSE(settingGetValue(find("profile_setting"), &value));
    EXPECT_FALSE(settingSetValue(find("list_setting"), 1));
}

TEST_F(SettingValueTest, RangeFollowsTheTypeAndMode)
{
    const struct {
        const char *name;
        int64_t min;
        int64_t max;
    } cases[] = {
        { "u8_setting", 10, 200 },
        { "i8_setting", -50, 50 },
        { "u16_setting", 0, 60000 },
        { "i16_setting", -1000, 1000 },
        { "u32_setting", 0, UINT32_MAX },
        { "i32_setting", -1000000, 1000000 },
        { "mode_setting", 0, 2 },
        { "flag_setting", 0, 1 },
    };
    for (const auto &c : cases) {
        int64_t min, max;
        settingGetRange(find(c.name), &min, &max);
        EXPECT_EQ(min, c.min) << c.name;
        EXPECT_EQ(max, c.max) << c.name;
    }
}

TEST_F(SettingValueTest, EachTypeReadsBackWhatWasWritten)
{
    const struct {
        const char *name;
        int64_t value;
    } cases[] = {
        { "u8_setting", 200 },
        { "i8_setting", -50 },
        { "u16_setting", 60000 },
        { "i16_setting", -1000 },
        { "u32_setting", 4000000000LL },
        { "i32_setting", -1000000 },
    };
    for (const auto &c : cases) {
        EXPECT_TRUE(settingSetValue(find(c.name), c.value)) << c.name;
        EXPECT_EQ(get(c.name), c.value) << c.name;
    }
    EXPECT_EQ(testConfig()->u32, 4000000000U);
    EXPECT_EQ(testConfig()->i16, -1000);
}

TEST_F(SettingValueTest, ValuesOutsideTheRangeLeaveTheSettingAlone)
{
    testConfigMutable()->u8 = 50;
    EXPECT_FALSE(settingSetValue(find("u8_setting"), 9));
    EXPECT_FALSE(settingSetValue(find("u8_setting"), 201));
    EXPECT_FALSE(settingSetValue(find("i32_setting"), 1000001));
    EXPECT_FALSE(settingSetValue(find("i32_setting"), -1000001));
    EXPECT_FALSE(settingSetValue(find("u32_setting"), -1));
    EXPECT_EQ(testConfig()->u8, 50);
    EXPECT_EQ(testConfig()->i32, 0);
}

TEST_F(SettingValueTest, LookupRefusesEmptyEntriesAndIndexesPastTheEnd)
{
    EXPECT_FALSE(settingSetValue(find("mode_setting"), 1));
    EXPECT_FALSE(settingSetValue(find("mode_setting"), 3));
    EXPECT_TRUE(settingSetValue(find("mode_setting"), 2));
    EXPECT_EQ(get("mode_setting"), 2);
}

TEST_F(SettingValueTest, BitsetChangesOnlyItsOwnBit)
{
    testConfigMutable()->flags = 0xF0;
    EXPECT_EQ(get("flag_setting"), 0);

    EXPECT_TRUE(settingSetValue(find("flag_setting"), 1));
    EXPECT_EQ(testConfig()->flags, 0xF4);
    EXPECT_EQ(get("flag_setting"), 1);

    EXPECT_TRUE(settingSetValue(find("flag_setting"), 0));
    EXPECT_EQ(testConfig()->flags, 0xF0);
    EXPECT_FALSE(settingSetValue(find("flag_setting"), 2));
}
