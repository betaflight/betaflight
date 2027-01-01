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
#include <stdbool.h>
#include <stdio.h>

#include <limits.h>

#include <math.h>

#define USE_BARO

extern "C" {
    #include "platform.h"
    #include "target.h"
    #include "cli/settings.h"
    #include "cms/cms.h"
    #include "cms/cms_menu_gps_rescue.h"
    #include "cms/cms_menu_quick.h"
    #include "cms/cms_types.h"
    #include "fc/rc_modes.h"
    #include "fc/runtime_config.h"
    #include "flight/pid.h"
    #include "osd/osd.h"
    #include "pg/autopilot.h"
    #include "pg/pg_ids.h"
    #include "sensors/gyro.h"

    PG_REGISTER(osdConfig_t, osdConfig, PG_OSD_CONFIG, 0);
    PG_REGISTER(gyroConfig_t, gyroConfig, PG_GYRO_CONFIG, 0);

    static pidProfile_t testPidProfile;
    pidProfile_t *currentPidProfile = &testPidProfile;

    void cmsMenuOpen(void);
    const void *cmsMenuBack(displayPort_t *pDisplay);
    uint16_t cmsHandleKey(displayPort_t *pDisplay, uint8_t key);
    extern CMS_Menu *currentMenu;    // Points to top entry of the current page
}

#include "unittest_macros.h"
#include "unittest_displayport.h"
#include "gtest/gtest.h"

CMS_Menu cmsx_menuQuick = {
    .onEnter = NULL,
    .onExit = NULL,
    .onDisplayUpdate = NULL,
    .entries = NULL,
};


TEST(CMSUnittest, TestCmsDisplayPortRegister)
{
    cmsInit();
    displayPort_t *displayPort = displayPortTestInit();
    for (int ii = 0; ii < CMS_MAX_DEVICE; ++ii) {
        const bool registered = cmsDisplayPortRegister(displayPort);
        EXPECT_TRUE(registered);
    }
    const bool registered = cmsDisplayPortRegister(displayPort);
    EXPECT_FALSE(registered);
}

TEST(CMSUnittest, TestCmsMenuOpen)
{
    cmsInit();
    displayPort_t *displayPort = displayPortTestInit();
    displayGrab(displayPort);
    cmsDisplayPortRegister(displayPort);

    cmsMenuOpen();
}

TEST(CMSUnittest, TestCmsMenuExit0)
{
    cmsInit();
    displayPort_t *displayPort = displayPortTestInit();
    cmsDisplayPortRegister(displayPort);

    cmsMenuOpen();
    const void *exit = cmsMenuExit(displayPort, (void*)0);
    EXPECT_EQ(NULL, exit);
}

TEST(CMSUnittest, TestCmsMenuExit1)
{
    cmsInit();
    displayPort_t *displayPort = displayPortTestInit();
    cmsDisplayPortRegister(displayPort);

    cmsMenuOpen();
    const void *exit = cmsMenuExit(displayPort, (void*)0);
    EXPECT_EQ(NULL, exit);
}

TEST(CMSUnittest, TestCmsMenuBack)
{
    cmsInit();
    displayPort_t *displayPort = displayPortTestInit();
    cmsDisplayPortRegister(displayPort);

    cmsMenuOpen();
    const void *exit = cmsMenuBack(displayPort);
    EXPECT_EQ(NULL, exit);
}

TEST(CMSUnittest, TestCmsMenuKey)
{
#define KEY_ENTER   0
#define KEY_UP      1
#define KEY_DOWN    2
#define KEY_LEFT    3
#define KEY_RIGHT   4
#define KEY_ESC     5
#define BUTTON_TIME   250 // msec
#define BUTTON_PAUSE  500 // msec
    cmsInit();
    displayPort_t *displayPort = &testDisplayPort;
    cmsDisplayPortRegister(displayPort);

    cmsMenuOpen();
    uint16_t result = cmsHandleKey(displayPort, KEY_ESC);
    EXPECT_EQ(BUTTON_PAUSE, result);
}
// Opens the GPS rescue menu with the given ap_hover_throttle, presses one key a number of times on
// THROTTLE HOV, leaves the menu and returns the ap_hover_throttle it wrote back
static uint16_t hoverThrottleAfterKeys(uint16_t hoverThrottle, cms_key_e key, int count)
{
    cmsInit();
    displayPort_t *displayPort = displayPortTestInit();
    cmsDisplayPortRegister(displayPort);
    cmsMenuOpen();

    autopilotConfigMutable()->hoverThrottle = hoverThrottle;
    cmsMenuChange(displayPort, &cmsx_menuGpsRescue);

    // the menu opens with the cursor on its first entry
    const OSD_Entry *entry = cmsx_menuGpsRescue.entries;
    while (entry->text && strcmp(entry->text, "THROTTLE HOV") != 0) {
        cmsHandleKey(displayPort, CMS_KEY_DOWN);
        entry++;
    }
    EXPECT_NE(nullptr, entry->text);

    for (int i = 0; i < count; i++) {
        cmsHandleKey(displayPort, key);
    }

    cmsMenuBack(displayPort);

    return autopilotConfig()->hoverThrottle;
}

TEST(CMSUnittest, TestHoverThrottleStepsBetweenZeroAndLowestFixedValue)
{
    // up from 0 (no fixed hover throttle) goes to the lowest fixed value, and back down to 0
    EXPECT_EQ(AUTOPILOT_HOVER_THROTTLE_FIXED_MIN, hoverThrottleAfterKeys(0, CMS_KEY_RIGHT, 1));
    EXPECT_EQ(AUTOPILOT_HOVER_THROTTLE_FIXED_MIN + 1, hoverThrottleAfterKeys(0, CMS_KEY_RIGHT, 2));
    EXPECT_EQ(0, hoverThrottleAfterKeys(AUTOPILOT_HOVER_THROTTLE_FIXED_MIN, CMS_KEY_LEFT, 1));
    EXPECT_EQ(0, hoverThrottleAfterKeys(AUTOPILOT_HOVER_THROTTLE_FIXED_MIN, CMS_KEY_LEFT, 2));
    EXPECT_EQ(0, hoverThrottleAfterKeys(0, CMS_KEY_LEFT, 1));

    // the fixed range itself steps as before
    EXPECT_EQ(AUTOPILOT_HOVER_THROTTLE_FIXED_MIN, hoverThrottleAfterKeys(AUTOPILOT_HOVER_THROTTLE_FIXED_MIN + 1, CMS_KEY_LEFT, 1));
    EXPECT_EQ(AUTOPILOT_HOVER_THROTTLE_MAX, hoverThrottleAfterKeys(AUTOPILOT_HOVER_THROTTLE_MAX, CMS_KEY_RIGHT, 1));
}

TEST(CMSUnittest, TestHoverThrottleBelowLowestFixedValueIsShownAsZero)
{
    // a value written over MSP or the CLI and not saved yet
    EXPECT_EQ(0, hoverThrottleAfterKeys(2, CMS_KEY_RIGHT, 0));
    EXPECT_EQ(AUTOPILOT_HOVER_THROTTLE_FIXED_MIN, hoverThrottleAfterKeys(2, CMS_KEY_RIGHT, 1));
    EXPECT_EQ(0, hoverThrottleAfterKeys(AUTOPILOT_HOVER_THROTTLE_FIXED_MIN - 1, CMS_KEY_LEFT, 1));
}

// STUBS

extern "C" {
static const OSD_Entry menuMainEntries[] =
{
    {"-- MAIN MENU --", OME_Label, NULL, NULL},
    {"SAVE&REBOOT", OME_OSD_Exit, cmsMenuExit, (void*)1},
    {"EXIT", OME_OSD_Exit, cmsMenuExit, (void*)0},
    {NULL, OME_END, NULL, NULL}
};
CMS_Menu cmsx_menuMain = {
#ifdef CMS_MENU_DEBUG
    .GUARD_text = "MENUMAIN",
    .GUARD_type = OME_MENU,
#endif
    .onEnter = NULL,
    .onExit = NULL,
    .onDisplayUpdate = NULL,
    .entries = menuMainEntries,
};
const char * const lookupTableRescueAltitudeMode[] = { "MAX_ALT", "FIXED_ALT", "CURRENT_ALT" };
uint8_t armingFlags;
int16_t debug[4];
float rcData[18];
void delay(uint32_t) {}
uint32_t micros(void) { return 0; }
uint32_t millis(void) { return 0; }
void saveConfigAndNotify(void) {}
void stopMotors(void) {}
void motorShutdown(void) {}
void systemReset(void) {}
void setArmingDisabled(armingDisableFlags_e flag) { UNUSED(flag); }
void unsetArmingDisabled(armingDisableFlags_e flag) { UNUSED(flag); }
bool IS_RC_MODE_ACTIVE(boxId_e) { return false; }
void setRebootRequired(void) {}
bool getRebootRequired(void) { return false; }
}
