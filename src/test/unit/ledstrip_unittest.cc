/*
 * This file is part of Cleanflight.
 *
 * Cleanflight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Cleanflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Cleanflight.  If not, see <http://www.gnu.org/licenses/>.
 */
#include <stdint.h>
#include <stdlib.h>
#include <stddef.h>
#include <string.h>

#include <limits.h>

//#define DEBUG_LEDSTRIP

extern "C" {
    #include "platform.h"
    #include "build/build_config.h"

    #include "common/axis.h"
    #include "common/color.h"
    #include "common/utils.h"

    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "pg/rx.h"

    #include "drivers/io.h"
    #include "drivers/light_ws2811strip.h"
    #include "drivers/timer.h"
    #include "timer_def.h"

    #include "config/config.h"
    #include "fc/rc_controls.h"
    #include "fc/rc_modes.h"
    #include "fc/runtime_config.h"

    #include "io/gps.h"
    #include "io/ledstrip.h"

    #include "rx/rx.h"

    #include "sensors/battery.h"

    #include "scheduler/scheduler.h"

    #include "target.h"
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

extern "C" {
    extern uint8_t highestYValueForNorth;
    extern uint8_t lowestYValueForSouth;
    extern uint8_t highestXValueForWest;
    extern uint8_t lowestXValueForEast;

    extern uint8_t ledGridRows;

    extern ledCounts_t ledCounts;

    void reevaluateLedConfig();

    PG_REGISTER(batteryConfig_t, batteryConfig, PG_BATTERY_CONFIG, 0);

    static void prepareLedStripStatusProfileTest(void)
    {
        ledStripConfigMutable()->ledstrip_profile = LED_PROFILE_STATUS;
    }
}

TEST(LedStripTest, parseLedStripConfig)
{
    prepareLedStripStatusProfileTest();

    // given
    memset(&ledStripStatusModeConfigMutable()->ledConfigs, 0, sizeof(ledStripStatusModeConfigMutable()->ledConfigs));

    // and
    static const ledConfig_t expectedLedStripConfig[WS2811_LED_STRIP_LENGTH] = {
            DEFINE_LED(9, 9, 0, LD(SOUTH), LF(FLIGHT_MODE), LO(WARNING)),
            DEFINE_LED(10, 10, 0, LD(SOUTH), LF(FLIGHT_MODE), LO(WARNING)),
            DEFINE_LED(11, 11, 0, LD(SOUTH), LF(ARM_STATE), LO(INDICATOR)),
            DEFINE_LED(11, 11, 0, LD(EAST), LF(ARM_STATE), LO(INDICATOR)),
            DEFINE_LED(10, 10, 0, LD(EAST), LF(FLIGHT_MODE), 0),

            DEFINE_LED(10, 5, 0, LD(SOUTH), LF(FLIGHT_MODE), 0),
            DEFINE_LED(11, 4, 0, LD(SOUTH), LF(FLIGHT_MODE), 0),
            DEFINE_LED(12, 3, 0, LD(SOUTH), LF(ARM_STATE), LO(INDICATOR)),
            DEFINE_LED(12, 2, 0, LD(NORTH), LF(ARM_STATE), LO(INDICATOR)),
            DEFINE_LED(11, 1, 0, LD(NORTH), LF(FLIGHT_MODE), 0),
            DEFINE_LED(10, 0, 0, LD(NORTH), LF(FLIGHT_MODE), 0),

            DEFINE_LED(7, 0, 0, LD(NORTH), LF(FLIGHT_MODE), LO(WARNING)),
            DEFINE_LED(6, 0, 1, LD(NORTH), LF(COLOR), LO(WARNING)),
            DEFINE_LED(5, 0, 1, LD(NORTH), LF(COLOR), LO(WARNING)),
            DEFINE_LED(4, 0, 0, LD(NORTH), LF(FLIGHT_MODE), LO(WARNING)),

            DEFINE_LED(2, 0, 0, LD(NORTH), LF(FLIGHT_MODE), 0),
            DEFINE_LED(1, 1, 0, LD(NORTH), LF(FLIGHT_MODE), 0),
            DEFINE_LED(0, 2, 0, LD(NORTH), LF(ARM_STATE), LO(INDICATOR)),
            DEFINE_LED(0, 3, 0, LD(WEST), LF(ARM_STATE), LO(INDICATOR)),
            DEFINE_LED(1, 4, 0, LD(WEST), LF(FLIGHT_MODE), 0),
            DEFINE_LED(2, 5, 0, LD(WEST), LF(FLIGHT_MODE), 0),

            DEFINE_LED(1, 10, 0, LD(WEST), LF(FLIGHT_MODE), 0),
            DEFINE_LED(0, 11, 0, LD(WEST), LF(ARM_STATE), LO(INDICATOR)),
            DEFINE_LED(0, 11, 0, LD(SOUTH), LF(ARM_STATE), LO(INDICATOR)),
            DEFINE_LED(1, 10, 0, LD(SOUTH), LF(FLIGHT_MODE), LO(WARNING)),
            DEFINE_LED(2, 9, 0, LD(SOUTH), LF(FLIGHT_MODE), LO(WARNING)),

            DEFINE_LED(7, 7, 14, 0, LF(THRUST_RING), 0),
            DEFINE_LED(8, 7, 15, 0, LF(THRUST_RING), 0),
            DEFINE_LED(8, 8, 14, 0, LF(THRUST_RING), 0),
            DEFINE_LED(7, 8, 15, 0, LF(THRUST_RING), 0),

            0,
            0
    };

    // and
    const char *ledStripConfigCommands[] = {
            // Spider quad

            // right rear cluster
            "9,9:S:FW:0",
            "10,10:S:FW:0",
            "11,11:S:IA:0",
            "11,11:E:IA:0",
            "10,10:E:F:0",

            // right front cluster
            "10,5:S:F:0",
            "11,4:S:F:0",
            "12,3:S:IA:0",
            "12,2:N:IA:0",
            "11,1:N:F:0",
            "10,0:N:F:0",

            // center front cluster
            "7,0:N:FW:0",
            "6,0:N:CW:1",
            "5,0:N:CW:1",
            "4,0:N:FW:0",

            // left front cluster
            "2,0:N:F:0",
            "1,1:N:F:0",
            "0,2:N:IA:0",
            "0,3:W:IA:0",
            "1,4:W:F:0",
            "2,5:W:F:0",

            // left rear cluster
            "1,10:W:F:0",
            "0,11:W:IA:0",
            "0,11:S:IA:0",
            "1,10:S:FW:0",
            "2,9:S:FW:0",

            // thrust ring
            "7,7::R:14",
            "8,7::R:15",
            "8,8::R:14",
            "7,8::R:15"
    };

    // when
    for (uint8_t index = 0; index < ARRAYLEN(ledStripConfigCommands); index++) {
        EXPECT_TRUE(parseLedStripConfig(index, ledStripConfigCommands[index]));
    }

    // then
    EXPECT_EQ(30, ledCounts.count);
    EXPECT_EQ(4, ledCounts.ring);

    // and
    for (uint8_t index = 0; index < WS2811_LED_STRIP_LENGTH; index++) {
#ifdef DEBUG_LEDSTRIP
        printf("iteration: %d\n", index);
#endif
        EXPECT_EQ(expectedLedStripConfig[index], ledStripStatusModeConfig()->ledConfigs[index]);
    }

    // then
    EXPECT_EQ(12, ledGridRows);

    // then
    EXPECT_EQ(5, highestXValueForWest);
    EXPECT_EQ(7, lowestXValueForEast);
    EXPECT_EQ(5, highestYValueForNorth);
    EXPECT_EQ(6, lowestYValueForSouth);
}

TEST(LedStripTest, smallestGridWithCenter)
{
    prepareLedStripStatusProfileTest();

    // given
    memset(&ledStripStatusModeConfigMutable()->ledConfigs, 0, sizeof(ledStripStatusModeConfigMutable()->ledConfigs));

    // and
    static const ledConfig_t testLedConfigs[] = {
        DEFINE_LED(2, 2, 0, LD(EAST), LF(ARM_STATE), LO(INDICATOR)),
        DEFINE_LED(2, 1, 0, LD(NORTH) | LD(EAST), LF(FLIGHT_MODE), LO(WARNING)),
        DEFINE_LED(2, 0, 0, LD(NORTH), LF(ARM_STATE), LO(INDICATOR)),
        DEFINE_LED(1, 0, 0, LD(NORTH) | LD(WEST), LF(FLIGHT_MODE), LO(WARNING)),
        DEFINE_LED(0, 0, 0, LD(WEST), LF(ARM_STATE), LO(INDICATOR)),
        DEFINE_LED(0, 1, 0, LD(SOUTH) | LD(WEST), LF(FLIGHT_MODE), LO(WARNING)),
        DEFINE_LED(0, 2, 0, LD(SOUTH), LF(ARM_STATE), LO(INDICATOR))
    };
    memcpy(&ledStripStatusModeConfigMutable()->ledConfigs, &testLedConfigs, sizeof(testLedConfigs));

    // when
    reevaluateLedConfig();

    // then
    EXPECT_EQ(3, ledGridRows);
    EXPECT_EQ(0, highestXValueForWest);
    EXPECT_EQ(2, lowestXValueForEast);
    EXPECT_EQ(0, highestYValueForNorth);
    EXPECT_EQ(2, lowestYValueForSouth);
}

TEST(LedStripTest, smallestGrid)
{
    prepareLedStripStatusProfileTest();

    // given
    memset(&ledStripStatusModeConfigMutable()->ledConfigs, 0, sizeof(ledStripStatusModeConfigMutable()->ledConfigs));

    // and
    static const ledConfig_t testLedConfigs[] = {
        DEFINE_LED(1, 1, 0, LD(SOUTH) | LD(EAST), LF(FLIGHT_MODE), LO(INDICATOR)),
        DEFINE_LED(1, 0, 0, LD(NORTH) | LD(EAST), LF(FLIGHT_MODE), LO(INDICATOR)),
        DEFINE_LED(0, 0, 0, LD(NORTH) | LD(WEST), LF(FLIGHT_MODE), LO(INDICATOR)),
        DEFINE_LED(0, 1, 0, LD(SOUTH) | LD(WEST), LF(FLIGHT_MODE), LO(INDICATOR))
    };
    memcpy(&ledStripStatusModeConfigMutable()->ledConfigs, &testLedConfigs, sizeof(testLedConfigs));

    // when
    reevaluateLedConfig();

    // then
    EXPECT_EQ(2, ledGridRows);
    EXPECT_EQ(0, highestXValueForWest);
    EXPECT_EQ(1, lowestXValueForEast);
    EXPECT_EQ(0, highestYValueForNorth);
    EXPECT_EQ(1, lowestYValueForSouth);
}

hsvColor_t testColors[LED_CONFIGURABLE_COLOR_COUNT];

extern hsvColor_t *colors;

#define TEST_COLOR_COUNT 4

TEST(ColorTest, parseColor)
{
    prepareLedStripStatusProfileTest();

    // given
    memset(ledStripStatusModeConfigMutable()->colors, 0, sizeof(hsvColor_t) * LED_CONFIGURABLE_COLOR_COUNT);

    // and
    const hsvColor_t expectedColors[TEST_COLOR_COUNT] = {
            //  H    S    V
            {   0,   0,   0 },
            {   1,   1,   1 },
            { 359, 255, 255 },
            { 333,  22,   1 }
    };

    const char *testColors[TEST_COLOR_COUNT] = {
            "0,0,0",
            "1,1,1",
            "359,255,255",
            "333,22,1"
    };

    // when
    for (uint8_t index = 0; index < TEST_COLOR_COUNT; index++) {
#ifdef DEBUG_LEDSTRIP
        printf("parse iteration: %d\n", index);
#endif

        parseColor(index, testColors[index]);
    }

    // then

    for (uint8_t index = 0; index < TEST_COLOR_COUNT; index++) {
#ifdef DEBUG_LEDSTRIP
        printf("iteration: %d\n", index);
#endif

        EXPECT_EQ(expectedColors[index].h, ledStripStatusModeConfig()->colors[index].h);
        EXPECT_EQ(expectedColors[index].s, ledStripStatusModeConfig()->colors[index].s);
        EXPECT_EQ(expectedColors[index].v, ledStripStatusModeConfig()->colors[index].v);
    }
}

TEST(LedStripTest, simpleRendererUsesExplicitField)
{
    ledStripStatusModeConfig_t *race = ledStripProfileConfigMutable(LED_PROFILE_RACE);
    const ledConfig_t rainbowLed = LED_MOV_FUNCTION(LED_FUNCTION_COLOR) | LED_MOV_COLOR(COLOR_ORANGE)
        | LED_MOV_OVERLAY(LED_FLAG_OVERLAY(LED_OVERLAY_RAINBOW));

    for (int i = 0; i < LED_STRIP_MAX_LENGTH; i++) {
        race->ledConfigs[i] = rainbowLed;
    }

    race->profile_renderer = LED_PROFILE_RENDERER_SIMPLE;
    EXPECT_TRUE(ledStripProfileUsesSimpleRenderer(race));

    race->profile_renderer = LED_PROFILE_RENDERER_OVERLAY;
    EXPECT_FALSE(ledStripProfileUsesSimpleRenderer(race));
}

TEST(LedStripTest, defaultRenderers)
{
    const pgRegistry_t *profiles = pgFind(PG_LED_STRIP_PROFILES);
    const pgRegistry_t *status = pgFind(PG_LED_STRIP_STATUS_MODE_CONFIG);

    ASSERT_NE(nullptr, profiles);
    ASSERT_NE(nullptr, status);
    pgReset(profiles);
    pgReset(status);

    EXPECT_EQ(LED_PROFILE_RENDERER_SIMPLE, ledStripProfileConfig(LED_PROFILE_RACE)->profile_renderer);
    EXPECT_EQ(LED_PROFILE_RENDERER_SIMPLE, ledStripProfileConfig(LED_PROFILE_BEACON)->profile_renderer);
    EXPECT_EQ(LED_PROFILE_RENDERER_OVERLAY, ledStripProfileConfig(LED_PROFILE_STATUS)->profile_renderer);
    EXPECT_TRUE(ledStripProfileUsesSimpleRenderer(ledStripProfileConfig(LED_PROFILE_RACE)));
    EXPECT_TRUE(ledStripProfileUsesSimpleRenderer(ledStripProfileConfig(LED_PROFILE_BEACON)));
    EXPECT_FALSE(ledStripProfileUsesSimpleRenderer(ledStripProfileConfig(LED_PROFILE_STATUS)));
}

TEST(LedStripTest, raceColorDoesNotMutateLayout)
{
    ledStripStatusModeConfig_t *race = ledStripProfileConfigMutable(LED_PROFILE_RACE);
    const ledConfig_t solid = LED_MOV_FUNCTION(LED_FUNCTION_COLOR) | LED_MOV_COLOR(COLOR_ORANGE);

    for (int i = 0; i < LED_STRIP_MAX_LENGTH; i++) {
        race->ledConfigs[i] = solid;
    }
    race->profile_brightness = 40;
    race->colors[COLOR_ORANGE].h = 123;

    ledStripConfigMutable()->ledstrip_race_color = COLOR_RED;

    EXPECT_EQ(COLOR_ORANGE, ledGetColor(&race->ledConfigs[0]));
    EXPECT_EQ(solid, race->ledConfigs[0]);
    EXPECT_EQ(40, race->profile_brightness);
    EXPECT_EQ(123, race->colors[COLOR_ORANGE].h);
    EXPECT_TRUE(ledStripProfileUsesSimpleRenderer(race));
}

TEST(LedStripTest, profileBrightnessRange)
{
    EXPECT_TRUE(ledStripProfileBrightnessIsValid(LED_STRIP_PROFILE_BRIGHTNESS_USE_MASTER));
    EXPECT_TRUE(ledStripProfileBrightnessIsValid(LED_STRIP_PROFILE_BRIGHTNESS_OFF));
    EXPECT_TRUE(ledStripProfileBrightnessIsValid(LED_STRIP_BRIGHTNESS_MIN));
    EXPECT_TRUE(ledStripProfileBrightnessIsValid(LED_STRIP_BRIGHTNESS_MAX));
    EXPECT_FALSE(ledStripProfileBrightnessIsValid(2));
    EXPECT_FALSE(ledStripProfileBrightnessIsValid(4));
    EXPECT_FALSE(ledStripProfileBrightnessIsValid(101));
}

TEST(LedStripTest, profileBlinkTimingRange)
{
    EXPECT_TRUE(ledStripProfileBlinkFlashOrGapIsValid(0));
    EXPECT_TRUE(ledStripProfileBlinkFlashOrGapIsValid(LED_BLINK_FLASH_MS_MIN));
    EXPECT_TRUE(ledStripProfileBlinkFlashOrGapIsValid(LED_BLINK_FLASH_MS_MAX));
    EXPECT_FALSE(ledStripProfileBlinkFlashOrGapIsValid(1));
    EXPECT_FALSE(ledStripProfileBlinkFlashOrGapIsValid(19));
    EXPECT_EQ(0, ledStripProfileBlinkFlashOrGapCliValue(19));
    EXPECT_EQ(LED_BLINK_FLASH_MS_MIN, ledStripProfileBlinkFlashOrGapCliValue(LED_BLINK_FLASH_MS_MIN));

    EXPECT_TRUE(ledStripProfileBlinkPauseIsValid(0));
    EXPECT_TRUE(ledStripProfileBlinkPauseIsValid(LED_BLINK_PAUSE_MS_MIN_FLASH));
    EXPECT_FALSE(ledStripProfileBlinkPauseIsValid(99));
    EXPECT_EQ(0, ledStripProfileBlinkPauseCliValue(50));
}

TEST(LedStripTest, loadMasterConfigVersion3)
{
    ledStripConfig_t v3;
    memset(&v3, 0, sizeof(v3));
    v3.ledstrip_visual_beeper = 0;
    v3.ledstrip_profile = LED_PROFILE_RACE;
    v3.ledstrip_race_color = COLOR_RED;
    v3.ledstrip_brightness = 80;
    v3.ledstrip_rainbow_delta = 10;
    v3.ledstrip_rainbow_freq = 90;

    const size_t v3Size = offsetof(ledStripConfig_t, ledstrip_larson_step);
    const pgRegistry_t *reg = pgFind(PG_LED_STRIP_CONFIG);

    ASSERT_NE(nullptr, reg);
    EXPECT_EQ(3, pgVersion(reg));
    EXPECT_TRUE(pgLoad(reg, &v3, (int)v3Size, 3));
    EXPECT_EQ(LED_PROFILE_RACE, ledStripConfig()->ledstrip_profile);
    EXPECT_EQ(COLOR_RED, ledStripConfig()->ledstrip_race_color);
    EXPECT_EQ(80, ledStripConfig()->ledstrip_brightness);
    EXPECT_EQ(LED_LARSON_STEP_DEFAULT, ledStripConfig()->ledstrip_larson_step);
    EXPECT_EQ(LED_BLINK_PATTERN_DOUBLE, ledStripConfig()->ledstrip_blink_pattern);
    EXPECT_EQ(LED_BLINK_FLASH_MS_DEFAULT, ledStripConfig()->ledstrip_blink_flash_ms);
    EXPECT_EQ(LED_BLINK_GAP_MS_DEFAULT, ledStripConfig()->ledstrip_blink_gap_ms);
    EXPECT_EQ(LED_BLINK_PAUSE_MS_DEFAULT, ledStripConfig()->ledstrip_blink_pause_ms);
}

TEST(LedStripTest, blinkPatternAutoUsesDouble)
{
    ledStripConfigMutable()->ledstrip_blink_pattern = LED_BLINK_PATTERN_AUTO;
    ledStripProfileConfigMutable(LED_PROFILE_STATUS)->profile_blink_pattern = LED_BLINK_PATTERN_AUTO;

    EXPECT_EQ(LED_BLINK_PATTERN_DOUBLE, ledStripProfileGetBlinkPattern(LED_PROFILE_STATUS));

    ledStripProfileConfigMutable(LED_PROFILE_STATUS)->profile_blink_pattern = LED_BLINK_PATTERN_FLASH;
    EXPECT_EQ(LED_BLINK_PATTERN_FLASH, ledStripProfileGetBlinkPattern(LED_PROFILE_STATUS));
}

TEST(LedStripTest, raceResetCopiesStatusPalette)
{
    const pgRegistry_t *status = pgFind(PG_LED_STRIP_STATUS_MODE_CONFIG);
    const pgRegistry_t *profiles = pgFind(PG_LED_STRIP_PROFILES);

    ASSERT_NE(nullptr, status);
    ASSERT_NE(nullptr, profiles);
    pgReset(status);
    ledStripStatusModeConfigMutable()->colors[0].h = 123;
    pgReset(profiles);

    EXPECT_EQ(123, ledStripProfileConfig(LED_PROFILE_RACE)->colors[0].h);
    EXPECT_EQ(LED_PROFILE_RENDERER_SIMPLE, ledStripProfileConfig(LED_PROFILE_RACE)->profile_renderer);
}

TEST(LedStripTest, blinkCycleFlashAndDouble)
{
    ledStripConfigMutable()->ledstrip_blink_pattern = LED_BLINK_PATTERN_FLASH;
    ledStripConfigMutable()->ledstrip_blink_flash_ms = 100;
    ledStripConfigMutable()->ledstrip_blink_gap_ms = 80;
    ledStripConfigMutable()->ledstrip_blink_pause_ms = 1300;
    ledStripProfileConfigMutable(LED_PROFILE_STATUS)->profile_blink_pattern = LED_BLINK_PATTERN_AUTO;
    ledStripProfileConfigMutable(LED_PROFILE_STATUS)->profile_blink_flash_ms = 0;
    ledStripProfileConfigMutable(LED_PROFILE_STATUS)->profile_blink_gap_ms = 0;
    ledStripProfileConfigMutable(LED_PROFILE_STATUS)->profile_blink_pause_ms = 0;

    EXPECT_EQ(1400u, ledStripProfileGetBlinkCycleMs(LED_PROFILE_STATUS));

    ledStripProfileConfigMutable(LED_PROFILE_STATUS)->profile_blink_pattern = LED_BLINK_PATTERN_DOUBLE;
    EXPECT_EQ(1580u, ledStripProfileGetBlinkCycleMs(LED_PROFILE_STATUS));
}

TEST(LedStripTest, loadStatusConfigVersion0)
{
    ledStripStatusModeConfig_t v0;
    memset(&v0, 0, sizeof(v0));
    v0.ledstrip_aux_channel = 4;
    v0.colors[0].h = 123;

    const size_t v0Size = offsetof(ledStripStatusModeConfig_t, profile_brightness);
    const pgRegistry_t *reg = pgFind(PG_LED_STRIP_STATUS_MODE_CONFIG);

    ASSERT_NE(nullptr, reg);
    EXPECT_EQ(0, pgVersion(reg));
    EXPECT_TRUE(pgLoad(reg, &v0, (int)v0Size, 0));
    EXPECT_EQ(4, ledStripStatusModeConfig()->ledstrip_aux_channel);
    EXPECT_EQ(123, ledStripStatusModeConfig()->colors[0].h);
    EXPECT_EQ(LED_STRIP_PROFILE_BRIGHTNESS_USE_MASTER, ledStripStatusModeConfig()->profile_brightness);
    EXPECT_STREQ("STATUS", ledStripStatusModeConfig()->profileName);
    EXPECT_EQ(LED_PROFILE_RENDERER_OVERLAY, ledStripStatusModeConfig()->profile_renderer);

    const pgRegistry_t *profiles = pgFind(PG_LED_STRIP_PROFILES);
    ASSERT_NE(nullptr, profiles);
    pgReset(profiles);
    EXPECT_EQ(LED_PROFILE_RENDERER_SIMPLE, ledStripProfileConfig(LED_PROFILE_RACE)->profile_renderer);
    EXPECT_EQ(LED_PROFILE_RENDERER_SIMPLE, ledStripProfileConfig(LED_PROFILE_BEACON)->profile_renderer);
    EXPECT_EQ(123, ledStripProfileConfig(LED_PROFILE_RACE)->colors[0].h);
    EXPECT_STREQ("RACE", ledStripProfileConfig(LED_PROFILE_RACE)->profileName);
    EXPECT_STREQ("BEACON", ledStripProfileConfig(LED_PROFILE_BEACON)->profileName);
}

static void fillProfileMspValues(ledStripStatusModeConfig_t *profile)
{
    memset(profile, 0, sizeof(*profile));
    profile->profile_brightness = 80;
    profile->profile_larson_step = 15;
    profile->profile_rainbow_delta = 10;
    profile->profile_rainbow_freq = 120;
    profile->profile_blink_pattern = LED_BLINK_PATTERN_DOUBLE;
    profile->profile_blink_flash_ms = 100;
    profile->profile_blink_gap_ms = 80;
    profile->profile_blink_pause_ms = 1300;
    profile->profile_renderer = LED_PROFILE_RENDERER_OVERLAY;
}

TEST(LedStripTest, mspProfileValuesRoundTrip)
{
    ledStripStatusModeConfig_t profile;
    fillProfileMspValues(&profile);

    uint8_t buf[LED_STRIP_PROFILE_MSP_VALUES_SIZE];
    sbuf_t dst;
    sbufInit(&dst, buf, buf + sizeof(buf));
    ledStripProfileMspWriteValues(&dst, &profile);

    ledStripStatusModeConfig_t decoded;
    memset(&decoded, 0x5a, sizeof(decoded));
    sbuf_t src;
    sbufInit(&src, buf, buf + sizeof(buf));
    EXPECT_TRUE(ledStripProfileMspReadValues(&src, &decoded));
    EXPECT_EQ(80, decoded.profile_brightness);
    EXPECT_EQ(15, decoded.profile_larson_step);
    EXPECT_EQ(10, decoded.profile_rainbow_delta);
    EXPECT_EQ(120, decoded.profile_rainbow_freq);
    EXPECT_EQ(LED_BLINK_PATTERN_DOUBLE, decoded.profile_blink_pattern);
    EXPECT_EQ(100, decoded.profile_blink_flash_ms);
    EXPECT_EQ(80, decoded.profile_blink_gap_ms);
    EXPECT_EQ(1300, decoded.profile_blink_pause_ms);
    EXPECT_EQ(LED_PROFILE_RENDERER_OVERLAY, decoded.profile_renderer);
}

TEST(LedStripTest, mspProfileValuesRejectsInvalid)
{
    ledStripStatusModeConfig_t seed;
    fillProfileMspValues(&seed);
    uint8_t buf[LED_STRIP_PROFILE_MSP_VALUES_SIZE];
    sbuf_t dst;
    sbufInit(&dst, buf, buf + sizeof(buf));
    ledStripProfileMspWriteValues(&dst, &seed);

    ledStripStatusModeConfig_t profile;
    sbuf_t src;

    sbufInit(&src, buf, buf + 3);
    EXPECT_FALSE(ledStripProfileMspReadValues(&src, &profile));

    buf[0] = 3; // brightness 2-4 is invalid
    sbufInit(&src, buf, buf + sizeof(buf));
    EXPECT_FALSE(ledStripProfileMspReadValues(&src, &profile));
    buf[0] = 80;

    buf[6] = LED_BLINK_PATTERN_COUNT;
    sbufInit(&src, buf, buf + sizeof(buf));
    EXPECT_FALSE(ledStripProfileMspReadValues(&src, &profile));
    buf[6] = LED_BLINK_PATTERN_DOUBLE;

    buf[7] = 10; // flash 10 ms is below LED_BLINK_FLASH_MS_MIN
    buf[8] = 0;
    sbufInit(&src, buf, buf + sizeof(buf));
    EXPECT_FALSE(ledStripProfileMspReadValues(&src, &profile));
    buf[7] = 100;

    buf[13] = LED_PROFILE_RENDERER_COUNT;
    sbufInit(&src, buf, buf + sizeof(buf));
    EXPECT_FALSE(ledStripProfileMspReadValues(&src, &profile));
}

TEST(LedStripTest, mspProfileColorsRejectsHue)
{
    ledStripStatusModeConfig_t profile;
    memset(&profile, 0, sizeof(profile));
    uint8_t buf[LED_CONFIGURABLE_COLOR_COUNT * 4];
    sbuf_t dst;
    sbufInit(&dst, buf, buf + sizeof(buf));
    ledStripProfileMspWriteColors(&dst, &profile);

    buf[0] = (HSV_HUE_MAX + 1) & 0xff;
    buf[1] = (HSV_HUE_MAX + 1) >> 8;
    sbuf_t src;
    sbufInit(&src, buf, buf + sizeof(buf));
    EXPECT_FALSE(ledStripProfileMspReadColors(&src, &profile));
}

TEST(LedStripTest, mspProfileLedsRoundTrip)
{
    ledStripStatusModeConfig_t profile;
    memset(&profile, 0, sizeof(profile));
    profile.ledConfigs[0] = 0x01020304;
    profile.ledConfigs[1] = 0xaabbccdd;

    uint8_t buf[8];
    sbuf_t dst;
    sbufInit(&dst, buf, buf + sizeof(buf));
    ledStripProfileMspWriteLeds(&dst, &profile, 0, 2);

    ledStripStatusModeConfig_t decoded;
    memset(&decoded, 0, sizeof(decoded));
    sbuf_t src;
    sbufInit(&src, buf, buf + sizeof(buf));
    EXPECT_TRUE(ledStripProfileMspReadLeds(&src, &decoded, 0, 2));
    EXPECT_EQ(0x01020304u, decoded.ledConfigs[0]);
    EXPECT_EQ(0xaabbccddu, decoded.ledConfigs[1]);

    sbufInit(&src, buf, buf + 3);
    EXPECT_FALSE(ledStripProfileMspReadLeds(&src, &decoded, 0, 1));
}

TEST(LedStripTest, profileEepromGrowth)
{
    const size_t statusV0Size = offsetof(ledStripStatusModeConfig_t, profile_brightness);
    const size_t statusSize = sizeof(ledStripStatusModeConfig_t);
    const size_t profilesSize = sizeof(ledStripStatusModeConfig_t) * LED_STRIP_SIMPLE_PROFILE_COUNT;
    const size_t eepromGrowth = (statusSize - statusV0Size) + profilesSize;

    EXPECT_GT(statusSize, statusV0Size);
    EXPECT_LT(eepromGrowth, 4096u);
}

extern "C" {

uint8_t armingFlags = 0;
uint8_t stateFlags = 0;
uint16_t flightModeFlags = 0;
float rcCommand[4];
float rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT];
extern boxBitmask_t rcModeActivationMask;
gpsSolutionData_t gpsSol;

uint8_t gnssGetMinSats(void) { return 4; }

batteryState_e getBatteryState(void)
{
    return BATTERY_OK;
}

void ws2811LedStripInit(ioTag_t ioTag, ledStripFormatRGB_e ledFormat)
{
    UNUSED(ioTag);
    UNUSED(ledFormat);
}

bool ws2811UpdateStrip(uint8_t) {return true;}

void setLedValue(uint16_t index, const uint8_t value)
{
    UNUSED(index);
    UNUSED(value);
}

void setLedHsv(uint16_t index, const hsvColor_t *color)
{
    UNUSED(index);
    UNUSED(color);
}

void getLedHsv(uint16_t index, hsvColor_t *color)
{
    UNUSED(index);
    UNUSED(color);
}


void scaleLedValue(uint16_t index, const uint8_t scalePercent)
{
    UNUSED(index);
    UNUSED(scalePercent);
}

void setStripColor(const hsvColor_t *color)
{
    UNUSED(color);
}

void setStripColors(const hsvColor_t *colors)
{
    UNUSED(colors);
}

bool isWS2811LedStripReady(void) { return false; }

void delay(uint32_t ms)
{
    UNUSED(ms);
    return;
}

uint32_t micros(void) { return 0; }

uint32_t millis(void) { return 0; }

bool shouldSoundBatteryAlarm(void) { return false; }
bool featureIsEnabled(uint32_t mask)
{
    UNUSED(mask);
    return false;
}

void tfp_sprintf(char *, char*, ...) { }

int scaleRange(int x, int srcMin, int srcMax, int destMin, int destMax)
{
    UNUSED(x);
    UNUSED(srcMin);
    UNUSED(srcMax);
    UNUSED(destMin);
    UNUSED(destMax);

    return 0;
}

float scaleRangef(float x, float srcMin, float srcMax, float destMin, float destMax)
{
    UNUSED(x);
    UNUSED(srcMin);
    UNUSED(srcMax);
    UNUSED(destMin);
    UNUSED(destMax);

    return 0;
}

bool failsafeIsActive() { return false; }
bool isRxReceivingSignal() { return true; }

bool isBeeperOn() { return false; };

uint8_t calculateBatteryPercentageRemaining() { return 0; }
uint32_t getEstimatedAltitudeCm() { return 0; }

bool sensors(uint32_t mask)
{
    UNUSED(mask);
    return false;
};

bool isArmingDisabled(void) { return false; }

uint8_t getRssiPercent(void) { return 0; }

bool isCrashFlipModeActive(void) { return false; }

void ws2811LedStripEnable(void) { }

void setUsedLedCount(unsigned) { }
void pinioBoxTaskControl(void) {}
void rescheduleTask(taskId_e, timeDelta_t){}
void schedulerIgnoreTaskExecTime(void) {}
void schedulerIgnoreTaskExecRate(void) {}
bool schedulerGetIgnoreTaskExecTime() { return false; }
void schedulerSetNextStateTime(timeDelta_t) {}
}
