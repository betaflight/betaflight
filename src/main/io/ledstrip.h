/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#include "common/color.h"
#include "common/time.h"

#include "drivers/io_types.h"
#include "drivers/light_ws2811strip.h"

#include "pg/pg.h"

#define TASK_LEDSTRIP_RATE_HZ 60

#define LED_CONFIGURABLE_COLOR_COUNT   16
#define LED_MODE_COUNT                  6
#define LED_DIRECTION_COUNT             6
#define LED_BASEFUNCTION_COUNT          10

#define LED_STRIP_BRIGHTNESS_MIN        5
#define LED_STRIP_BRIGHTNESS_MAX        100
#define LED_STRIP_RAINBOW_FREQ_MIN      1
#define LED_STRIP_RAINBOW_FREQ_MAX      2000
#define LED_OVERLAY_COUNT               7
#define LED_SPECIAL_COLOR_COUNT        11

#define LED_POS_OFFSET                  0
#define LED_FUNCTION_OFFSET             8
#define LED_OVERLAY_OFFSET             12
#define LED_COLOR_OFFSET               22
#define LED_DIRECTION_OFFSET           26

#define LED_POS_BITCNT                  8
#define LED_FUNCTION_BITCNT             4
#define LED_OVERLAY_BITCNT              10
#define LED_COLOR_BITCNT                4
#define LED_DIRECTION_BITCNT            6

#define LED_MOV_POS(pos) ((pos) << LED_POS_OFFSET)
#define LED_MOV_FUNCTION(func) ((func) << LED_FUNCTION_OFFSET)
#define LED_MOV_OVERLAY(overlay) ((overlay) << LED_OVERLAY_OFFSET)
#define LED_MOV_COLOR(colorId) ((colorId) << LED_COLOR_OFFSET)
#define LED_MOV_DIRECTION(direction) ((direction) << LED_DIRECTION_OFFSET)

#define LED_BIT_MASK(len) ((1 << (len)) - 1)

#define LED_POS_MASK LED_MOV_POS(((1 << LED_POS_BITCNT) - 1))
#define LED_FUNCTION_MASK LED_MOV_FUNCTION(((1 << LED_FUNCTION_BITCNT) - 1))
#define LED_OVERLAY_MASK LED_MOV_OVERLAY(((1 << LED_OVERLAY_BITCNT) - 1))
#define LED_COLOR_MASK LED_MOV_COLOR(((1 << LED_COLOR_BITCNT) - 1))
#define LED_DIRECTION_MASK LED_MOV_DIRECTION(((1 << LED_DIRECTION_BITCNT) - 1))

#define LED_FLAG_OVERLAY(id) (1 << (id))
#define LED_FLAG_DIRECTION(id) (1 << (id))

#define LED_X_BIT_OFFSET 4
#define LED_Y_BIT_OFFSET 0
#define LED_XY_MASK      0x0F
#define CALCULATE_LED_XY(x, y) ((((x) & LED_XY_MASK) << LED_X_BIT_OFFSET) | (((y) & LED_XY_MASK) << LED_Y_BIT_OFFSET))

#define LED_TARGET_UPDATE_US 20

typedef enum {
    COLOR_BLACK = 0,
    COLOR_WHITE,
    COLOR_RED,
    COLOR_ORANGE,
    COLOR_YELLOW,
    COLOR_LIME_GREEN,
    COLOR_GREEN,
    COLOR_MINT_GREEN,
    COLOR_CYAN,
    COLOR_LIGHT_BLUE,
    COLOR_BLUE,
    COLOR_DARK_VIOLET,
    COLOR_MAGENTA,
    COLOR_DEEP_PINK,
    COLOR_COUNT
} colorId_e;

typedef enum {
    LED_MODE_ORIENTATION = 0,
    LED_MODE_HEADFREE,
    LED_MODE_HORIZON,
    LED_MODE_ANGLE,
    LED_MODE_MAG,
    LED_MODE_BARO,
    LED_SPECIAL,
    LED_AUX_CHANNEL
} ledModeIndex_e;

typedef enum {
    LED_SCOLOR_DISARMED = 0,
    LED_SCOLOR_ARMED,
    LED_SCOLOR_ANIMATION,
    LED_SCOLOR_BACKGROUND,
    LED_SCOLOR_BLINKBACKGROUND,
    LED_SCOLOR_GPSNOSATS,
    LED_SCOLOR_GPSNOLOCK,
    LED_SCOLOR_GPSLOCKED
} ledSpecialColorIds_e;

typedef enum {
    LED_DIRECTION_NORTH = 0,
    LED_DIRECTION_EAST,
    LED_DIRECTION_SOUTH,
    LED_DIRECTION_WEST,
    LED_DIRECTION_UP,
    LED_DIRECTION_DOWN
} ledDirectionId_e;

typedef enum {
    LED_FUNCTION_COLOR,
    LED_FUNCTION_FLIGHT_MODE,
    LED_FUNCTION_ARM_STATE,
    LED_FUNCTION_BATTERY,
    LED_FUNCTION_RSSI,
    LED_FUNCTION_GPS,
    LED_FUNCTION_THRUST_RING,
    LED_FUNCTION_GPS_BAR,
    LED_FUNCTION_BATTERY_BAR,
    LED_FUNCTION_ALTITUDE
} ledBaseFunctionId_e;

typedef enum {
    LED_OVERLAY_THROTTLE,
    LED_OVERLAY_RAINBOW,
    LED_OVERLAY_LARSON_SCANNER,
    LED_OVERLAY_BLINK,
    LED_OVERLAY_VTX,
    LED_OVERLAY_INDICATOR,
    LED_OVERLAY_WARNING
} ledOverlayId_e;

typedef enum {
    LED_PROFILE_RACE = 0,
    LED_PROFILE_BEACON,
#ifdef USE_LED_STRIP_STATUS_MODE
    LED_PROFILE_STATUS,
#endif
    LED_PROFILE_COUNT
} ledProfile_e;

typedef enum {
    LED_BLINK_PATTERN_ALTERNATE = 1, // Flash: single flash + pause
    LED_BLINK_PATTERN_BEACON = 3,    // Double flash: flash + gap + flash + pause
} ledBlinkPattern_e;

#define LED_BLINK_PATTERN_DOUBLE_DEPRECATED 2

uint8_t migrateLedBlinkPattern(uint8_t pattern);

#define MAX_LED_PROFILE_NAME_LENGTH 8u

typedef struct modeColorIndexes_s {
    uint8_t color[LED_DIRECTION_COUNT];
} modeColorIndexes_t;

typedef struct specialColorIndexes_s {
    uint8_t color[LED_SPECIAL_COLOR_COUNT];
} specialColorIndexes_t;

typedef uint32_t ledConfig_t;

typedef struct ledCounts_s {
    uint8_t count;
    uint8_t ring;
    uint8_t larson;
    uint8_t ringSeqLen;
} ledCounts_t;

typedef struct ledStripConfig_s {
    uint8_t ledstrip_visual_beeper;
    ioTag_t ioTag;
    ledStripFormatRGB_e ledstrip_grb_rgb;
    ledProfile_e ledstrip_profile;
    colorId_e ledstrip_race_color;
    colorId_e ledstrip_beacon_color;
    uint16_t ledstrip_beacon_period_ms;
    uint8_t ledstrip_beacon_percent;
    uint8_t ledstrip_beacon_armed_only;
    colorId_e ledstrip_visual_beeper_color;
    uint8_t ledstrip_brightness;
    uint16_t ledstrip_rainbow_delta;
    uint16_t ledstrip_rainbow_freq;
    uint16_t ledstrip_larson_freq;
    uint16_t ledstrip_blink_period_ms;
    uint16_t ledstrip_blink_on_ms;
    uint8_t ledstrip_blink_pattern;
    uint16_t ledstrip_blink_flash_ms;
    uint16_t ledstrip_blink_gap_ms;
    uint16_t ledstrip_blink_pause_ms;
} ledStripConfig_t;

PG_DECLARE(ledStripConfig_t, ledStripConfig);

#if defined(USE_LED_STRIP_STATUS_MODE)
#define LED_STRIP_PROFILE_BRIGHTNESS_USE_MASTER 0
#define LED_STRIP_PROFILE_BRIGHTNESS_OFF 1 // dimmer bottom; driver output 0

static inline bool ledStripProfileBrightnessIsValid(uint8_t brightness)
{
    return brightness == LED_STRIP_PROFILE_BRIGHTNESS_USE_MASTER
        || brightness == LED_STRIP_PROFILE_BRIGHTNESS_OFF
        || (brightness >= LED_STRIP_BRIGHTNESS_MIN && brightness <= LED_STRIP_BRIGHTNESS_MAX);
}
#define LED_STRIP_PROFILE_OVERLAY_USE_MASTER 0
#define LED_LARSON_FREQ_DEFAULT 15
#define LED_BLINK_PERIOD_MS_DEFAULT 500
#define LED_BLINK_ON_MS_DEFAULT 250
#define LED_BLINK_FLASH_MS_DEFAULT 120
#define LED_BLINK_FLASH_MS_MIN 20
#define LED_BLINK_FLASH_MS_MAX 300
#define LED_BLINK_PAUSE_MS_MIN 200
#define LED_BLINK_PAUSE_MS_MIN_ALTERNATE 100
#define LED_BLINK_PAUSE_MS_MAX 2000
#define LED_BLINK_GAP_MS_DEFAULT 120
#define LED_BLINK_PAUSE_MS_DEFAULT 2000

static inline bool ledStripProfileBlinkFlashOrGapIsValid(uint16_t value)
{
    return value == 0 || (value >= LED_BLINK_FLASH_MS_MIN && value <= LED_BLINK_FLASH_MS_MAX);
}

static inline bool ledStripProfileBlinkPauseIsValid(uint16_t value)
{
    return value == 0 || (value >= LED_BLINK_PAUSE_MS_MIN_ALTERNATE && value <= LED_BLINK_PAUSE_MS_MAX);
}

static inline uint16_t ledStripProfileBlinkFlashOrGapCliValue(uint16_t value)
{
    return ledStripProfileBlinkFlashOrGapIsValid(value) ? value : 0;
}

static inline uint16_t ledStripProfileBlinkPauseCliValue(uint16_t value)
{
    return ledStripProfileBlinkPauseIsValid(value) ? value : 0;
}

typedef struct ledStripStatusModeConfig_s {
    ledConfig_t ledConfigs[LED_STRIP_MAX_LENGTH];
    hsvColor_t colors[LED_CONFIGURABLE_COLOR_COUNT];
    modeColorIndexes_t modeColors[LED_MODE_COUNT];
    specialColorIndexes_t specialColors;
    uint8_t ledstrip_aux_channel;
    uint8_t profile_brightness; // 0 = master, 1 = off, else 5-100
    uint16_t profile_larson_freq; // 0 = use ledStripConfig()->ledstrip_larson_freq, else 1-255
    uint16_t profile_rainbow_delta; // 0 = use ledStripConfig()->ledstrip_rainbow_delta
    uint16_t profile_rainbow_freq; // 0 = use ledStripConfig()->ledstrip_rainbow_freq, else 1-2000
    uint16_t profile_blink_period; // 0 = use ledStripConfig()->ledstrip_blink_period_ms, else 50-10000
    uint16_t profile_blink_on_ms; // 0 = use ledStripConfig()->ledstrip_blink_on_ms, else 1-10000
    uint8_t profile_blink_pattern; // 0 = use ledStripConfig()->ledstrip_blink_pattern, else LED_BLINK_PATTERN_*
    uint16_t profile_blink_flash_ms; // 0 = use ledStripConfig()->ledstrip_blink_flash_ms, else 20-300
    uint16_t profile_blink_gap_ms; // 0 = use ledStripConfig()->ledstrip_blink_gap_ms, else 20-300
    uint16_t profile_blink_pause_ms; // 0 = use ledStripConfig()->ledstrip_blink_pause_ms, else 100-2000 (Double flash: min 200 at runtime)
} ledStripStatusModeConfig_t;

typedef struct ledStripProfilesConfig_s {
    ledStripStatusModeConfig_t profiles[LED_PROFILE_COUNT];
    char profileNames[LED_PROFILE_COUNT][MAX_LED_PROFILE_NAME_LENGTH + 1];
} ledStripProfilesConfig_t;

PG_DECLARE(ledStripProfilesConfig_t, ledStripProfilesConfig);

const ledStripStatusModeConfig_t *ledStripProfileConfig(uint8_t profile);
ledStripStatusModeConfig_t *ledStripProfileConfigMutable(uint8_t profile);
const char *ledStripProfileName(uint8_t profile);
char *ledStripProfileNameMutable(uint8_t profile);
const ledStripStatusModeConfig_t *ledStripActiveProfileConfig(void);
ledStripStatusModeConfig_t *ledStripActiveProfileConfigMutable(void);

static inline const ledStripStatusModeConfig_t *ledStripStatusModeConfig(void)
{
    return ledStripProfileConfig(LED_PROFILE_STATUS);
}

static inline ledStripStatusModeConfig_t *ledStripStatusModeConfigMutable(void)
{
    return ledStripProfileConfigMutable(LED_PROFILE_STATUS);
}

void updateActiveLedProfilePointers(void);
void syncActiveLedProfileConfig(void);
bool loadLedStripConfig(const void *from, int size, int version);
bool loadLedStripProfilesConfig(const void *from, int size, int version);
void resetLedStripProfileRenderState(void);
bool ledStripProfileUsesSimpleRenderer(const ledStripStatusModeConfig_t *profile);
void syncSimpleLedProfilesFromConfig(void);

// MSP2 profile blob size (must match sbufWriteLedStripProfileConfig in msp.c).
#define LED_STRIP_PROFILE_MODE_COLOR_ENTRY_COUNT (LED_MODE_COUNT * LED_DIRECTION_COUNT + LED_SPECIAL_COLOR_COUNT + 1)
#define LED_STRIP_PROFILE_MSP_BLOB_TRAILING_SIZE 18 // overlay fields after AUX (already in MODE_COLOR_ENTRY_COUNT)
#define LED_STRIP_PROFILE_MSP_BLOB_SIZE (LED_STRIP_MAX_LENGTH * 4U + LED_CONFIGURABLE_COLOR_COUNT * 4U + LED_STRIP_PROFILE_MODE_COLOR_ENTRY_COUNT * 3U + LED_STRIP_PROFILE_MSP_BLOB_TRAILING_SIZE)
#define LED_STRIP_PROFILE_MSP_SET_PAYLOAD_SIZE (2U + LED_STRIP_PROFILE_MSP_BLOB_SIZE) // profileIndex + blob + optional active profile
#endif

#define LF(name) LED_FUNCTION_ ## name
#define LO(name) LED_FLAG_OVERLAY(LED_OVERLAY_ ## name)
#define LD(name) LED_FLAG_DIRECTION(LED_DIRECTION_ ## name)
#define DEFINE_LED(x, y, col, dir, func, ol) (LED_MOV_POS(CALCULATE_LED_XY(x, y)) | LED_MOV_COLOR(col) | LED_MOV_DIRECTION(dir) | LED_MOV_FUNCTION(func) | LED_MOV_OVERLAY(ol))

static inline uint8_t ledGetXY(const ledConfig_t *lcfg)         { return ((*lcfg >> LED_POS_OFFSET) & LED_BIT_MASK(LED_POS_BITCNT)); }
static inline uint8_t ledGetX(const ledConfig_t *lcfg)          { return ((*lcfg >> (LED_POS_OFFSET + LED_X_BIT_OFFSET)) & LED_XY_MASK); }
static inline uint8_t ledGetY(const ledConfig_t *lcfg)          { return ((*lcfg >> (LED_POS_OFFSET + LED_Y_BIT_OFFSET)) & LED_XY_MASK); }
static inline uint8_t ledGetFunction(const ledConfig_t *lcfg)   { return ((*lcfg >> LED_FUNCTION_OFFSET) & LED_BIT_MASK(LED_FUNCTION_BITCNT)); }
static inline uint8_t ledGetOverlay(const ledConfig_t *lcfg)    { return ((*lcfg >> LED_OVERLAY_OFFSET) & LED_BIT_MASK(LED_OVERLAY_BITCNT)); }
static inline uint8_t ledGetColor(const ledConfig_t *lcfg)      { return ((*lcfg >> LED_COLOR_OFFSET) & LED_BIT_MASK(LED_COLOR_BITCNT)); }
static inline uint8_t ledGetDirection(const ledConfig_t *lcfg)  { return ((*lcfg >> LED_DIRECTION_OFFSET) & LED_BIT_MASK(LED_DIRECTION_BITCNT)); }

static inline bool ledGetOverlayBit(const ledConfig_t *lcfg, int id) { return ((ledGetOverlay(lcfg) >> id) & 1); }
static inline bool ledGetDirectionBit(const ledConfig_t *lcfg, int id) { return ((ledGetDirection(lcfg) >> id) & 1); }

bool parseColor(int index, const char *colorConfig);

bool parseLedStripConfig(int ledIndex, const char *config);
void generateLedConfig(ledConfig_t *ledConfig, char *ledConfigBuffer, size_t bufferSize);
void reevaluateLedConfig(void);

void ledStripInit(void);
void ledStripEnable(void);
void ledStripDisable(void);
void ledStripUpdate(timeUs_t currentTimeUs);

bool setModeColor(ledModeIndex_e modeIndex, int modeColorIndex, int colorIndex);
bool setModeColorForProfile(uint8_t profile, ledModeIndex_e modeIndex, int modeColorIndex, int colorIndex);

void applyDefaultLedStripConfig(ledConfig_t *ledConfig);
void applyDefaultColors(hsvColor_t *colors);
void applyDefaultModeColors(modeColorIndexes_t *modeColors);
void applyDefaultSpecialColors(specialColorIndexes_t *specialColors);

void updateRequiredOverlay(void);

uint8_t getLedProfile(void);
void setLedProfile(uint8_t profile);
uint8_t getLedBrightness(void);
void setLedBrightness(uint8_t brightness);
uint8_t ledStripProfileGetBrightness(uint8_t profile);
void ledStripProfileSetBrightness(uint8_t profile, uint8_t brightness);
uint16_t ledStripProfileGetLarsonFreq(uint8_t profile);
uint16_t ledStripProfileGetRainbowDelta(uint8_t profile);
uint16_t ledStripProfileGetRainbowFreq(uint8_t profile);
uint16_t ledStripProfileGetBlinkPeriod(uint8_t profile);
uint16_t ledStripProfileGetBlinkOnMs(uint8_t profile);
uint8_t ledStripProfileGetBlinkPattern(uint8_t profile);
uint16_t ledStripProfileGetBlinkFlashMs(uint8_t profile);
uint16_t ledStripProfileGetBlinkGapMs(uint8_t profile);
uint16_t ledStripProfileGetBlinkPauseMs(uint8_t profile);
uint8_t ledStripGetActiveBrightness(void);
