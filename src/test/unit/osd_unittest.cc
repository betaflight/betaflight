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
#include <string.h>

extern "C" {
    #include "platform.h"

    #include "build/debug.h"

    #include "blackbox/blackbox.h"
    #include "blackbox/blackbox_io.h"

    #include "common/time.h"
    #include "common/vector.h"

    #include "config/config.h"
    #include "config/feature.h"

    #include "drivers/osd_symbols.h"
#ifdef USE_DSHOT_TELEMETRY
    #include "drivers/dshot.h"
#endif
    #include "drivers/persistent.h"
    #include "drivers/serial.h"

    #include "fc/core.h"
    #include "fc/rc_controls.h"
    #include "fc/rc_modes.h"
    #include "fc/runtime_config.h"

    #include "flight/gps_rescue.h"
    #include "flight/imu.h"
    #include "flight/mixer.h"
    #include "flight/pid.h"
    #include "flight/position.h"

    #include "io/beeper.h"
    #include "io/displayport_msp.h"
    #include "io/gps.h"

    #include "msp/msp_protocol.h"
    #include "msp/msp_serial.h"

    #include "osd/osd.h"
    #include "osd/osd_custom_text.h"
    #include "osd/osd_elements.h"
    #include "osd/osd_warnings.h"

    #include "pg/gps_rescue.h"
    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "pg/pilot.h"
    #include "pg/rx.h"

    #include "sensors/acceleration.h"
    #include "sensors/battery.h"

    #include "rx/rx.h"

    void osdUpdate(timeUs_t currentTimeUs);
    uint16_t osdGetAuxValue(uint8_t channel, uint16_t scale);
    void osdFormatTime(char * buff, osd_timer_precision_e precision, timeUs_t time);
    int osdConvertTemperatureToSelectedUnit(int tempInDegreesCelcius);

    uint16_t rssi;
    attitudeEulerAngles_t attitude;
    matrix33_t rMat;

    pidProfile_t *currentPidProfile;
    int16_t debug[DEBUG16_VALUE_COUNT];
    float rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT];
    uint8_t GPS_numSat;
    uint16_t GPS_distanceToHome;
    int16_t GPS_directionToHome;
    uint32_t GPS_distanceFlownInCm;
    int32_t GPS_coord[2];
    gpsSolutionData_t gpsSol;
    float motor[8];
    uint8_t simulationMotorCount;
#ifdef USE_DSHOT_TELEMETRY
    float simulationDshotRpm[MAX_SUPPORTED_MOTORS];
    unsigned simulationDshotRpmReads;
    bool useDshotTelemetry;
    dshotTelemetryState_t dshotTelemetryState;
#endif

    linkQualitySource_e linkQualitySource;

    acc_t acc;

    PG_REGISTER(batteryConfig_t, batteryConfig, PG_BATTERY_CONFIG, 0);
    PG_REGISTER_ARRAY(batteryProfile_t, BATTERY_PROFILE_COUNT, batteryProfiles, PG_BATTERY_PROFILES, 0);
    const batteryProfile_t *currentBatteryProfile;
    PG_REGISTER(blackboxConfig_t, blackboxConfig, PG_BLACKBOX_CONFIG, 0);
    PG_REGISTER(systemConfig_t, systemConfig, PG_SYSTEM_CONFIG, 0);
    PG_REGISTER(pilotConfig_t, pilotConfig, PG_PILOT_CONFIG, 0);
    PG_REGISTER(gpsRescueConfig_t, gpsRescueConfig, PG_GPS_RESCUE, 0);
    PG_REGISTER(imuConfig_t, imuConfig, PG_IMU_CONFIG, 0);
    PG_REGISTER(gpsConfig_t, gpsConfig, PG_GPS_CONFIG, 0);

    timeUs_t simulationTime = 0;
    batteryState_e simulationBatteryState;
    uint8_t simulationBatteryCellCount;
    uint16_t simulationBatteryVoltage;
    uint8_t simulationBatteryPercentage;
    int32_t simulationBatteryAmperage;
    uint32_t simulationMahDrawn;
    float simulationWhDrawn;
    int32_t simulationAltitude;
    int16_t simulationRssiDbm;
    int32_t simulationVerticalSpeed;
    uint16_t simulationCoreTemperature;
    bool simulationGpsHealthy;
    aslAltitudeState_e aslSimulationState = ALTITUDE_ASL_NORMAL;
    int mspTextColumn;
    int mspTextLength;
    char mspTextBuffer[OSD_HD_COLS];
}

uint32_t simulationFeatureFlags = FEATURE_GPS;

/* #define DEBUG_OSD */

#include "unittest_macros.h"
#include "unittest_displayport.h"
#include "gtest/gtest.h"

void setDefaultSimulationState()
{
    memset(osdElementConfigMutable(), 0, sizeof(osdElementConfig_t));

    rtcTime_t rtcTime = simulationTime / 1000;
    rtcSet(&rtcTime);

    osdConfigMutable()->enabled_stats = 0;
    osdConfigMutable()->framerate_hz = 12;
    osdConfigMutable()->rssi_dbm_alarm = -130;
#if ENABLE_OSD_ELEMENT_ALIGNMENT
    memset(osdConfigMutable()->item_alignment, 0, sizeof(osdConfigMutable()->item_alignment));
    osdResetValueWidths();
#endif
    timeConfigMutable()->tz_offsetMinutes = 0;

    rssi = 1024;

    simulationBatteryState = BATTERY_OK;
    simulationBatteryCellCount = 4;
    simulationBatteryVoltage = 1680;
    simulationBatteryPercentage = 100;
    simulationBatteryAmperage = 0;
    simulationMahDrawn = 0;
    simulationWhDrawn = 0;
    simulationAltitude = 0;
    simulationRssiDbm = -50;
    simulationVerticalSpeed = 0;
    simulationCoreTemperature = 0;
    simulationMotorCount = 4;
#ifdef USE_DSHOT_TELEMETRY
    memset(simulationDshotRpm, 0, sizeof(simulationDshotRpm));
    simulationDshotRpmReads = 0;
    useDshotTelemetry = false;
    memset(&dshotTelemetryState, 0, sizeof(dshotTelemetryState));
#endif
    simulationGpsHealthy = false;

    rcData[PITCH] = rcUsToNorm(1500);

    osdFlyTime = 0;

    DISABLE_ARMING_FLAG(ARMED);
}

void osdRefresh()
{
    while (osdUpdateCheck(simulationTime, 0)) {
        osdUpdate(simulationTime);
        simulationTime += 10;
    }
    simulationTime += 0.1e6;
}
/*
 * Performs a test of the OSD actions on arming.
 * (reused throughout the test suite)
 */
void doTestArm(bool testEmpty = true)
{
    // given
    // craft has been armed
    ENABLE_ARMING_FLAG(ARMED);

    simulationTime += 5e6;
    // when
    // sufficient OSD updates have been called
    osdRefresh();

    // then
    // arming alert displayed
    displayPortTestBufferSubstring(13, 8, "ARMED");

    // given
    // armed alert times out (0.5 seconds)
    simulationTime += 0.5e6;

    // when
    // sufficient OSD updates have been called
    osdRefresh();

    // then
    // arming alert disappears
#ifdef DEBUG_OSD
    displayPortTestPrint();
#endif
    if (testEmpty) {
        displayPortTestBufferIsEmpty();
    }
}

/*
 * Auxiliary function. Test is there're stats that must be shown
 */
bool isSomeStatEnabled(void)
{
    return (osdConfigMutable()->enabled_stats != 0);
}

/*
 * Performs a test of the OSD actions on disarming.
 * (reused throughout the test suite)
 */
void doTestDisarm()
{
    // given
    // craft is disarmed after having been armed
    DISABLE_ARMING_FLAG(ARMED);

    // when
    // sufficient OSD updates have been called
    osdRefresh();

    // then
    // post flight statistics displayed
    if (isSomeStatEnabled()) {
        unsigned enabledStats = osdConfigMutable()->enabled_stats;
        unsigned count = 0;
        while (enabledStats) {
           count += enabledStats & 1;
           enabledStats >>= 1;
        }

        displayPortTestBufferSubstring(9, 7 - count / 2, "--- STATS ---");
    }
}

void setupStats(void)
{
    // this set of enabled post flight statistics
    osdStatSetState(OSD_STAT_MAX_SPEED, true);
    osdStatSetState(OSD_STAT_MIN_BATTERY, true);
    osdStatSetState(OSD_STAT_MIN_RSSI, true);
    osdStatSetState(OSD_STAT_MAX_CURRENT, false);
    osdStatSetState(OSD_STAT_USED_MAH, false);
    osdStatSetState(OSD_STAT_MAX_ALTITUDE, true);
    osdStatSetState(OSD_STAT_BLACKBOX, false);
    osdStatSetState(OSD_STAT_END_BATTERY, true);
    osdStatSetState(OSD_STAT_RTC_DATE_TIME, true);
    osdStatSetState(OSD_STAT_MAX_DISTANCE, true);
    osdStatSetState(OSD_STAT_FLIGHT_DISTANCE, true);
    osdStatSetState(OSD_STAT_BLACKBOX_NUMBER, false);
    osdStatSetState(OSD_STAT_MAX_G_FORCE, false);
    osdStatSetState(OSD_STAT_MAX_ESC_TEMP, false);
    osdStatSetState(OSD_STAT_MAX_ESC_RPM, false);
}

void simulateFlight(void)
{
    // these conditions occur during flight
    rssi = 1024;
    gpsSol.groundSpeed = 500;
    GPS_distanceToHome = 20;
    GPS_distanceFlownInCm = 2000;
    simulationBatteryVoltage = 1580;
    simulationAltitude = 100;
    simulationTime += 1e6;
    while (osdUpdateCheck(simulationTime, 0)) {
        osdUpdate(simulationTime);
        simulationTime += 10;
    }

    rssi = 512;
    gpsSol.groundSpeed = 800;
    GPS_distanceToHome = 50;
    GPS_distanceFlownInCm = 10000;
    simulationBatteryVoltage = 1470;
    simulationAltitude = 150;
    simulationTime += 1e6;
    while (osdUpdateCheck(simulationTime, 0)) {
        osdUpdate(simulationTime);
        simulationTime += 10;
    }

    rssi = 256;
    gpsSol.groundSpeed = 200;
    GPS_distanceToHome = 100;
    GPS_distanceFlownInCm = 20000;
    simulationBatteryVoltage = 1520;
    simulationAltitude = 200;
    simulationTime += 1e6;
    while (osdUpdateCheck(simulationTime, 0)) {
        osdUpdate(simulationTime);
        simulationTime += 10;
    }

    rssi = 256;
    gpsSol.groundSpeed = 800;
    GPS_distanceToHome = 100;
    GPS_distanceFlownInCm = 10000;
    simulationBatteryVoltage = 1470;
    simulationAltitude = 200; // converts to 6.56168 feet which rounds to 6.6 in imperial units stats test
    simulationTime += 1e6;
    while (osdUpdateCheck(simulationTime, 0)) {
        osdUpdate(simulationTime);
        simulationTime += 10;
    }

    simulationBatteryVoltage = 1520;
    simulationTime += 1e6;
    while (osdUpdateCheck(simulationTime, 0)) {
        osdUpdate(simulationTime);
        simulationTime += 10;
    }

    rssi = 256;
    gpsSol.groundSpeed = 800;
    GPS_distanceToHome = 1150;
    GPS_distanceFlownInCm = 1050000;
    simulationBatteryVoltage = 1470;
    simulationAltitude = 200;
    simulationTime += 1e6;
    while (osdUpdateCheck(simulationTime, 0)) {
        osdUpdate(simulationTime);
        simulationTime += 10;
    }

    simulationBatteryVoltage = 1520;
    simulationTime += 1e6;
}

class OsdTest : public ::testing::Test
{
protected:
    static void SetUpTestCase() {
        displayPortTestInit();
    }

    virtual void SetUp() {
        setDefaultSimulationState();
        batteryProfilesMutable(0)->vbatmincellvoltage = 330;
        batteryProfilesMutable(0)->vbatmaxcellvoltage = 430;
        batteryProfilesMutable(0)->vbatfullcellvoltage = 410;
        batteryProfilesMutable(0)->batteryCapacity = 0;
        currentBatteryProfile = batteryProfiles(0);
        osdConfigMutable()->cap_alarm = 2200;
    }

    virtual void TearDown() {
        // Clean up the armed state without showing stats at the end of a test
        osdConfigMutable()->enabled_stats = 0;

        doTestDisarm();
    }
};

/*
 * Tests initialisation of the OSD and the power on splash screen.
 */
TEST_F(OsdTest, TestInit)
{
    // given
    // display port is initialised
    displayPortTestInit();

    // and
    // default state values are set
    setDefaultSimulationState();

    // and
    // this battery configuration (used for battery voltage elements)
    batteryProfilesMutable(0)->vbatmincellvoltage = 330;
    batteryProfilesMutable(0)->vbatmaxcellvoltage = 430;
    currentBatteryProfile = batteryProfiles(0);

    // when
    // OSD is initialised
    osdInit(&testDisplayPort, OSD_DISPLAYPORT_DEVICE_AUTO);

    osdRefresh();

    // then
    // display buffer should contain splash screen
    displayPortTestBufferSubstring(7, 10, "MENU:THR MID");
    displayPortTestBufferSubstring(11, 11, "+ YAW LEFT");
    displayPortTestBufferSubstring(11, 12, "+ PITCH UP");

    // when
    // splash screen timeout has elapsed
    simulationTime += 4e6;
    osdRefresh();

    // then
    // display buffer should be empty
#ifdef DEBUG_OSD
    displayPortTestPrint();
#endif
    displayPortTestBufferIsEmpty();
}

TEST(OsdAuxValueTest, AuxChannelMapsToRcChannelAfterMainChannels)
{
    // Give AUX1 and the last AUX channel distinct values to check which one is read.
    const float firstValue = rcData[NON_AUX_CHANNEL_COUNT];
    const float lastValue = rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT - 1];
    rcData[NON_AUX_CHANNEL_COUNT] = -1.0f;
    rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT - 1] = 1.0f;

    EXPECT_EQ(0, osdGetAuxValue(1, 200));
    EXPECT_EQ(200, osdGetAuxValue(MAX_AUX_CHANNEL_COUNT, 200));

    rcData[NON_AUX_CHANNEL_COUNT] = firstValue;
    rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT - 1] = lastValue;
}

/*
 * Tests visibility of the ARMED notification after arming.
 */
TEST_F(OsdTest, TestArm)
{
    doTestArm();
}

/*
 * Tests display and timeout of the post flight statistics screen after disarming.
 */
TEST_F(OsdTest, TestDisarm)
{
    doTestArm();

    doTestDisarm();

    // given
    // post flight stats times out (60 seconds)
    simulationTime += 60e6;

    // when
    // sufficient OSD updates have been called
    osdRefresh();

    // then
    // post flight stats screen disappears
#ifdef DEBUG_OSD
    displayPortTestPrint();
#endif
    displayPortTestBufferIsEmpty();
}

/*
 * Tests disarming and immediately rearming clears post flight stats and shows ARMED notification.
 */
TEST_F(OsdTest, TestDisarmWithImmediateRearm)
{
    doTestArm();

    doTestDisarm();

    doTestArm();
}

/*
 * Tests dismissing the statistics screen with pitch stick after disarming.
 */
TEST_F(OsdTest, TestDisarmWithDismissStats)
{
    doTestArm();

    doTestDisarm();

    // given
    // sticks have been moved
    rcData[PITCH] = rcUsToNorm(1800);

    // when
    // sufficient OSD updates have been called
    osdRefresh();

    // then
    // post flight stats screen disappears
#ifdef DEBUG_OSD
    displayPortTestPrint();
#endif
    displayPortTestBufferIsEmpty();
}

/*
 * Tests the calculation of timing in statistics
 */
TEST_F(OsdTest, TestStatsTiming)
{
    // given
    osdStatSetState(OSD_STAT_RTC_DATE_TIME, true);
    osdStatSetState(OSD_STAT_TIMER_1, true);
    osdStatSetState(OSD_STAT_TIMER_2, true);

    // and
    // this timer 1 configuration
    osdConfigMutable()->timers[OSD_TIMER_1] = OSD_TIMER(OSD_TIMER_SRC_TOTAL_ARMED, OSD_TIMER_PREC_HUNDREDTHS, 0);

    // and
    // this timer 2 configuration
    osdConfigMutable()->timers[OSD_TIMER_2] = OSD_TIMER(OSD_TIMER_SRC_LAST_ARMED, OSD_TIMER_PREC_SECOND, 0);

    // and
    // this RTC time
    dateTime_t dateTime;
    dateTime.year = 2017;
    dateTime.month = 11;
    dateTime.day = 19;
    dateTime.hours = 10;
    dateTime.minutes = 12;
    dateTime.seconds = 0;
    dateTime.millis = 0;
    rtcSetDateTime(&dateTime);

    // when
    // the craft is armed
    doTestArm();

    // and
    // these conditions occur during flight
    simulationTime += 1e6;
    osdRefresh();

    // and
    // the craft is disarmed
    doTestDisarm();

    // and
    // the craft is armed again
    doTestArm();

    // and
    // these conditions occur during flight
    simulationTime += 1e6;
    osdRefresh();

    // and
    // the craft is disarmed
    doTestDisarm();

    // then
    // statistics screen should display the following
    int row = 7;
    displayPortTestBufferSubstring(2, row++, "2017-11-19 10:12:");
    displayPortTestBufferSubstring(2, row++, "TOTAL ARM         : 00:13.60");
    displayPortTestBufferSubstring(2, row++, "LAST ARM          : 00:01");
}

TEST_F(OsdTest, TestRtcDateTimeVariantsUseTimezoneOffset)
{
    // given
    // this RTC time and timezone offset
    dateTime_t dateTime;
    dateTime.year = 2026;
    dateTime.month = 5;
    dateTime.day = 30;
    dateTime.hours = 22;
    dateTime.minutes = 30;
    dateTime.seconds = 15;
    dateTime.millis = 0;
    rtcSetDateTime(&dateTime);
    timeConfigMutable()->tz_offsetMinutes = 120;

    // when
    // the short date/time variant is formatted
    char buffer[FORMATTED_DATE_TIME_BUFSIZE];
    osdSetActiveElementTypeForTest(OSD_ELEMENT_TYPE_2);
    EXPECT_TRUE(osdFormatRtcDateTime(buffer));

    // then
    // the short date/time variant uses local time
    EXPECT_STREQ("05.31 00:30", buffer);

    // when
    // the time-only variant is formatted
    osdSetActiveElementTypeForTest(OSD_ELEMENT_TYPE_3);
    EXPECT_TRUE(osdFormatRtcDateTime(buffer));

    // then
    // the time-only variant uses local time
    EXPECT_STREQ("00:30:15", buffer);

    osdSetActiveElementTypeForTest(OSD_ELEMENT_TYPE_1);
}

/*
 * Tests the calculation of statistics with imperial unit output.
 */
TEST_F(OsdTest, TestStatsImperial)
{
    // given
    setupStats();

    // and
    // using imperial unit system
    osdConfigMutable()->units = UNIT_IMPERIAL;

    // and
    // a GPS fix is present
    stateFlags |= GPS_FIX | GPS_FIX_HOME;

    // when
    // the craft is armed
    doTestArm();

    // and
    simulateFlight();

    // and
    // the craft is disarmed
    doTestDisarm();

    // then
    // statistics screen should display the following
    int row = 5;
    displayPortTestBufferSubstring(2, row++, "MAX ALTITUDE      : 6.6%c", SYM_FT);
    displayPortTestBufferSubstring(2, row++, "MAX SPEED         : 17");
    displayPortTestBufferSubstring(2, row++, "MAX DISTANCE      : 3772%c", SYM_FT);
    displayPortTestBufferSubstring(2, row++, "FLIGHT DISTANCE   : 6.52%c", SYM_MILES);
    displayPortTestBufferSubstring(2, row++, "MIN BATTERY       : 14.70%c", SYM_VOLT);
    displayPortTestBufferSubstring(2, row++, "END BATTERY       : 15.20%c", SYM_VOLT);
    displayPortTestBufferSubstring(2, row++, "MIN RSSI          : 25%%");
}

/*
 * Tests the calculation of statistics with metric unit output.
 * (essentially an abridged version of the previous test
 */
TEST_F(OsdTest, TestStatsMetric)
{
    // given
    setupStats();

    // and
    // using metric unit system
    osdConfigMutable()->units = UNIT_METRIC;

    // when
    // the craft is armed
    doTestArm();

    // and
    simulateFlight();

    // and
    // the craft is disarmed
    doTestDisarm();

    // then
    // statistics screen should display the following
    int row = 5;
    displayPortTestBufferSubstring(2, row++, "MAX ALTITUDE      : 2.0%c", SYM_M);
    displayPortTestBufferSubstring(2, row++, "MAX SPEED         : 28");
    displayPortTestBufferSubstring(2, row++, "MAX DISTANCE      : 1.15%c", SYM_KM);
    displayPortTestBufferSubstring(2, row++, "FLIGHT DISTANCE   : 10.5%c", SYM_KM);
    displayPortTestBufferSubstring(2, row++, "MIN BATTERY       : 14.70%c", SYM_VOLT);
    displayPortTestBufferSubstring(2, row++, "END BATTERY       : 15.20%c", SYM_VOLT);
    displayPortTestBufferSubstring(2, row++, "MIN RSSI          : 25%%");
}

/*
 * Tests the calculation of statistics with metric unit output.
 * (essentially an abridged version of the previous test
 */
TEST_F(OsdTest, TestStatsMetricDistanceUnits)
{
    // given
    setupStats();

    // and
    // using metric unit system
    osdConfigMutable()->units = UNIT_METRIC;

    // when
    // the craft is armed
    doTestArm();

    // and
    simulateFlight();

    // and
    // the craft is disarmed
    doTestDisarm();

    // then
    // statistics screen should display the following
    int row = 5;
    displayPortTestBufferSubstring(2, row++, "MAX ALTITUDE      : 2.0%c", SYM_M);
    displayPortTestBufferSubstring(2, row++, "MAX SPEED         : 28");
    displayPortTestBufferSubstring(2, row++, "MAX DISTANCE      : 1.15%c", SYM_KM);
    displayPortTestBufferSubstring(2, row++, "FLIGHT DISTANCE   : 10.5%c", SYM_KM);
    displayPortTestBufferSubstring(2, row++, "MIN BATTERY       : 14.70%c", SYM_VOLT);
    displayPortTestBufferSubstring(2, row++, "END BATTERY       : 15.20%c", SYM_VOLT);
    displayPortTestBufferSubstring(2, row++, "MIN RSSI          : 25%%");
}

/*
 * Tests activation of alarms and element flashing.
 */
TEST_F(OsdTest, TestAlarms)
{
    // given
    sensorsSet(SENSOR_GPS);

    // and
    // the following OSD elements are visible
    osdElementConfigMutable()->item_pos[OSD_RSSI_VALUE]              = OSD_POS(8, 1)  | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_MAIN_BATT_VOLTAGE]       = OSD_POS(12, 1) | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_ITEM_TIMER_1]            = OSD_POS(20, 1) | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_ITEM_TIMER_2]            = OSD_POS(1, 1)  | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_REMAINING_TIME_ESTIMATE] = OSD_POS(1, 2)  | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_ALTITUDE]                = OSD_POS(23, 7) | OSD_PROFILE_1_FLAG;

    // and
    // this set of alarm values
    osdConfigMutable()->rssi_alarm = 20;
    osdConfigMutable()->cap_alarm  = 2200;
    osdConfigMutable()->alt_alarm  = 100; // meters

    osdAnalyzeActiveElements();

    // and
    // this timer 1 configuration
    osdConfigMutable()->timers[OSD_TIMER_1] = OSD_TIMER(OSD_TIMER_SRC_ON, OSD_TIMER_PREC_HUNDREDTHS, 5);
    EXPECT_EQ(OSD_TIMER_SRC_ON, OSD_TIMER_SRC(osdConfig()->timers[OSD_TIMER_1]));
    EXPECT_EQ(OSD_TIMER_PREC_HUNDREDTHS, OSD_TIMER_PRECISION(osdConfig()->timers[OSD_TIMER_1]));
    EXPECT_EQ(5, OSD_TIMER_ALARM(osdConfig()->timers[OSD_TIMER_1]));

    // and
    // this timer 2 configuration
    osdConfigMutable()->timers[OSD_TIMER_2] = OSD_TIMER(OSD_TIMER_SRC_TOTAL_ARMED, OSD_TIMER_PREC_SECOND, 2);
    EXPECT_EQ(OSD_TIMER_SRC_TOTAL_ARMED, OSD_TIMER_SRC(osdConfig()->timers[OSD_TIMER_2]));
    EXPECT_EQ(OSD_TIMER_PREC_SECOND, OSD_TIMER_PRECISION(osdConfig()->timers[OSD_TIMER_2]));
    EXPECT_EQ(2, OSD_TIMER_ALARM(osdConfig()->timers[OSD_TIMER_2]));

    // and
    // using the metric unit system
    osdConfigMutable()->units = UNIT_METRIC;

    // when
    // time is passing by
    simulationTime += 60e6;
    osdRefresh();

    // and
    // the craft is armed
    doTestArm(false);

    simulationTime += 70e6;
    osdRefresh();

    // then
    // no elements should flash as all values are out of alarm range
    for (int i = 0; i < 30; i++) {
        // Check for visibility every 100ms, elements should always be visible
        simulationTime += 0.1e6;
        osdRefresh();

#ifdef DEBUG_OSD
        printf("%d\n", i);
#endif
        displayPortTestBufferSubstring(1,  1, "%c01:", SYM_FLY_M); // only test the minute part of the timer
        displayPortTestBufferSubstring(8,  1, "%c99", SYM_RSSI);
        displayPortTestBufferSubstring(12, 1, "%c16.8%c", SYM_BATT_FULL, SYM_VOLT);
        displayPortTestBufferSubstring(20, 1, "%c04:", SYM_ON_M); // only test the minute part of the timer
        displayPortTestBufferSubstring(23, 7, "%c0.0%c", SYM_ALTITUDE, SYM_M);
    }

    // when
    // all values are out of range
    rssi = 128;
    simulationBatteryState = BATTERY_CRITICAL;
    simulationBatteryVoltage = 1350;
    simulationAltitude = 12000;
    simulationMahDrawn = 999999;

    simulationTime += 60e6;
    osdRefresh();

    // then
    // elements showing values in alarm range should flash
    simulationTime += 1000000;
    simulationTime -= simulationTime % 1000000;
    timeUs_t startTime = simulationTime;
    for (int i = 0; i < 15; i++) {
        // Blinking should happen at 2Hz
        simulationTime = startTime + i*0.25e6;
        osdRefresh();

#ifdef DEBUG_OSD
        printf("%d\n", i);
        displayPortTestPrint();
#endif
        if (i % 2 == 1) {
            displayPortTestBufferSubstring(8,  1, "%c12", SYM_RSSI);
            displayPortTestBufferSubstring(12, 1, "%c13.5%c", SYM_MAIN_BATT, SYM_VOLT);
            displayPortTestBufferSubstring(1,  1, "%c02:", SYM_FLY_M); // only test the minute part of the timer
            displayPortTestBufferSubstring(20, 1, "%c05:", SYM_ON_M); // only test the minute part of the timer
            displayPortTestBufferSubstring(23, 7, "%c120.0%c", SYM_ALTITUDE, SYM_M);
        } else {
            displayPortTestBufferIsEmpty();
        }
    }
}

TEST_F(OsdTest, TestCapacityAlarmUsesLegacyOsdAlarmWhenProfileCapacityIsUnset)
{
    // given
    batteryProfilesMutable(0)->batteryCapacity = 0;
    osdConfigMutable()->cap_alarm = 1800;

    // then
    EXPECT_EQ(1800, osdGetCapacityAlarm());
}

TEST_F(OsdTest, TestCapacityAlarmUsesCurrentBatteryProfileCapacity)
{
    // given
    osdConfigMutable()->cap_alarm = 2200;
    batteryProfilesMutable(0)->batteryCapacity = 1300;
    batteryProfilesMutable(1)->batteryCapacity = 3000;
    currentBatteryProfile = batteryProfiles(1);

    // then
    EXPECT_EQ(3000, osdGetCapacityAlarm());
    currentBatteryProfile = batteryProfiles(0);
    batteryProfilesMutable(1)->batteryCapacity = 0;
}

/*
 * Tests the RSSI OSD element.
 */
TEST_F(OsdTest, TestElementRssi)
{
    // given
    osdElementConfigMutable()->item_pos[OSD_RSSI_VALUE] = OSD_POS(8, 1) | OSD_PROFILE_1_FLAG;
    osdConfigMutable()->rssi_alarm = 0;

    osdAnalyzeActiveElements();

    // when
    rssi = 1024;
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(8, 1, "%c99", SYM_RSSI);

    // when
    rssi = 0;
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(8, 1, "%c 0", SYM_RSSI);

    // when
    rssi = 512;
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(8, 1, "%c50", SYM_RSSI);
}

/*
 * osd_rssi_alarm is settable up to 100 (settings.c). getRssiPercent() is clamped to 99 before
 * being written to the display buffer, but the alarm severity must be evaluated against the raw,
 * unclamped percentage -- otherwise a perfect 100% signal with rssi_alarm=100 spuriously reads
 * as critical, because the clamped 99 always fails "< 100".
 */
TEST_F(OsdTest, TestElementRssiAlarmSeverity)
{
    // given
    const uint8_t previousRssiAlarm = osdConfig()->rssi_alarm;
    osdElementConfigMutable()->item_pos[OSD_RSSI_VALUE] = OSD_POS(8, 1) | OSD_PROFILE_1_FLAG;
    osdConfigMutable()->rssi_alarm = 100;

    osdAnalyzeActiveElements();

    // when: true RSSI is a perfect 100%, alarm threshold is also the max (100)
    rssi = 1023;
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then: display clamps to 99 for formatting, but the alarm must not fire at a perfect signal
    displayPortTestBufferSubstring(8, 1, "%c99", SYM_RSSI);
    displayPortTestBufferAttrNoBits(8, 1, DISPLAYPORT_SEVERITY_CRITICAL);

    // cleanup: OsdTest::SetUp() does not reset rssi_alarm -- restore it so this test's value
    // doesn't leak into a later test that assumes a default.
    osdConfigMutable()->rssi_alarm = previousRssiAlarm;
}

/*
 * Tests the decimal compass bar at each cardinal heading and across the
 * north/360-degree wraparound.  Labels near either end of the nine-character
 * window must be shifted inward so the complete degree value remains visible.
 */
TEST_F(OsdTest, TestElementDecimalCompassBar)
{
    // given
    osdElementConfigMutable()->item_pos[OSD_DECIMAL_COMPASS_BAR] = OSD_POS(2, 3) | OSD_PROFILE_1_FLAG;

    osdAnalyzeActiveElements();

    const char headingLine = SYM_HEADING_LINE;
    const char headingDividedLine = SYM_HEADING_DIVIDED_LINE;
    const struct {
        int16_t headingDeciDegrees;
        char expected[10];
    } testCases[] = {
        { 3590, { '2', '7', '0', headingLine, '0', headingLine, headingDividedLine, '9', '0', '\0' } },
        {    0, { '2', '7', '0', headingLine, '0', headingLine, headingDividedLine, '9', '0', '\0' } },
        {   10, { '2', '7', '0', headingLine, '0', headingLine, headingDividedLine, '9', '0', '\0' } },
        {  900, { '0', headingLine, headingDividedLine, '9', '0', headingLine, '1', '8', '0', '\0' } },
        { 1800, { '9', '0', headingDividedLine, '1', '8', '0', '2', '7', '0', '\0' } },
        // Yaw is signed: -900 represents 270 degrees
        { -900, { '1', '8', '0', '2', '7', '0', headingDividedLine, headingLine, '0', '\0' } },
    };

    for (const auto &testCase : testCases) {
        SCOPED_TRACE(testCase.headingDeciDegrees);

        // when
        attitude.values.yaw = testCase.headingDeciDegrees;
        displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
        osdRefresh();

        // then
        displayPortTestBufferSubstring(2, 3, "%s", testCase.expected);
    }

    attitude.values.yaw = 0;
}

/*
 * Tests the instantaneous battery current OSD element.
 */
TEST_F(OsdTest, TestElementAmperage)
{
    // given
    osdElementConfigMutable()->item_pos[OSD_CURRENT_DRAW] = OSD_POS(1, 12) | OSD_PROFILE_1_FLAG;

    osdAnalyzeActiveElements();

    // when
    simulationBatteryAmperage = 0;
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(1, 12, "  0.00%c", SYM_AMP);

    // when
    simulationBatteryAmperage = 2156;
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(1, 12, " 21.56%c", SYM_AMP);

    // when
    simulationBatteryAmperage = 12345;
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(1, 12, "123.45%c", SYM_AMP);

    // when
    simulationBatteryAmperage = -156;
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(1, 12, " -1.56%c", SYM_AMP);

    // when
    simulationBatteryAmperage = -2156;
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(1, 12, "-21.56%c", SYM_AMP);

    // when
    simulationBatteryAmperage = -12345;
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(1, 12, "-123.45%c", SYM_AMP);
}

/*
 * Tests the battery capacity drawn OSD element.
 */
TEST_F(OsdTest, TestElementMahDrawn)
{
    // given
    osdElementConfigMutable()->item_pos[OSD_MAH_DRAWN] = OSD_POS(1, 11) | OSD_PROFILE_1_FLAG;

    osdAnalyzeActiveElements();

    // when
    simulationMahDrawn = 0;
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(1, 11, "   0%c", SYM_MAH);

    // when
    simulationMahDrawn = 4;
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(1, 11, "   4%c", SYM_MAH);

    // when
    simulationMahDrawn = 15;
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(1, 11, "  15%c", SYM_MAH);

    // when
    simulationMahDrawn = 246;
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(1, 11, " 246%c", SYM_MAH);

    // when
    simulationMahDrawn = 1042;
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(1, 11, "1042%c", SYM_MAH);
}

/*
 * Tests the instantaneous electrical power OSD element.
 */
TEST_F(OsdTest, TestElementPower)
{
    // given
    osdElementConfigMutable()->item_pos[OSD_POWER] = OSD_POS(1, 10)  | OSD_PROFILE_1_FLAG;

    osdAnalyzeActiveElements();

    // and
    simulationBatteryVoltage = 1000; // 10V

    // and
    simulationBatteryAmperage = 0; // 0A

    // when
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(1, 10, "   0W");

    // given
    simulationBatteryAmperage = 10; // 0.1A

    // when
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(1, 10, "   1W");

    // given
    simulationBatteryAmperage = 120; // 1.2A

    // when
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(1, 10, "  12W");

    // given
    simulationBatteryAmperage = 1230; // 12.3A

    // when
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(1, 10, " 123W");

    // given
    simulationBatteryAmperage = 12340; // 123.4A

    // when
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(1, 10, "1234W");
}

/*
 * Tests the altitude OSD element.
 */
TEST_F(OsdTest, TestElementAltitude)
{
    // given
    osdElementConfigMutable()->item_pos[OSD_ALTITUDE] = OSD_POS(23, 7) | OSD_PROFILE_1_FLAG;

    osdAnalyzeActiveElements();

    // and
    osdConfigMutable()->units = UNIT_METRIC;
    sensorsClear(SENSOR_GPS);

    // when
    simulationAltitude = 0;
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(23, 7, "%c-", SYM_ALTITUDE);

    // when
    sensorsSet(SENSOR_GPS);
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(23, 7, "%c0.0%c", SYM_ALTITUDE, SYM_M);

    // when
    simulationAltitude = 247;  // rounds to 2.5m
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(23, 7, "%c2.5%c", SYM_ALTITUDE, SYM_M);

    // when
    simulationAltitude = 4247;  // rounds to 42.5m
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(23, 7, "%c42.5%c", SYM_ALTITUDE, SYM_M);

    // when
    simulationAltitude = -247;  // rounds to -2.5m
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(23, 7, "%c-2.5%c", SYM_ALTITUDE, SYM_M);

    // when
    simulationAltitude = -70;
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(23, 7, "%c-0.7%c", SYM_ALTITUDE, SYM_M);

}

TEST_F(OsdTest, CameraFrameRestartsWhenTheLayoutChangesBetweenRows)
{
    osdInit(&testDisplayPort, OSD_DISPLAYPORT_DEVICE_AUTO);
    osdRefresh();
    simulationTime += 4e6;

    osdConfigMutable()->camera_frame_width = 7;
    osdConfigMutable()->camera_frame_height = 3;
    osdElementConfigMutable()->item_pos[OSD_CAMERA_FRAME] = OSD_POS(2, 1) | OSD_PROFILE_1_FLAG;
    osdAnalyzeActiveElements();
    osdDrawNextActiveElement(&testDisplayPort);
    osdDisplayActiveElement();
    displayPortTestBufferSubstring(2, 1, "%c%c", SYM_STICK_OVERLAY_CENTER, SYM_STICK_OVERLAY_HORIZONTAL);

    // Move the frame before the display draws the sides at the old position.
    osdElementConfigMutable()->item_pos[OSD_CAMERA_FRAME] = OSD_POS(17, 7) | OSD_PROFILE_1_FLAG;
    osdAnalyzeActiveElements();
    osdRefresh();
    displayPortTestBufferSubstring(17, 7, "%c%c", SYM_STICK_OVERLAY_CENTER, SYM_STICK_OVERLAY_HORIZONTAL);
    displayPortTestBufferSubstring(17, 8, "%c     %c", SYM_STICK_OVERLAY_VERTICAL, SYM_STICK_OVERLAY_VERTICAL);
    displayPortTestBufferSubstring(22, 9, "%c%c", SYM_STICK_OVERLAY_HORIZONTAL, SYM_STICK_OVERLAY_CENTER);
}

#ifdef USE_DSHOT_TELEMETRY
TEST_F(OsdTest, EscRpmRowsAreIndependentAndSkippedWithoutMotors)
{
    osdInit(&testDisplayPort, OSD_DISPLAYPORT_DEVICE_AUTO);
    osdRefresh();
    simulationTime += 4e6;
    useDshotTelemetry = true;
    osdElementConfigMutable()->item_pos[OSD_ESC_RPM] = OSD_POS(5, 2) | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_ESC_RPM_FREQ] = OSD_POS(15, 2) | OSD_PROFILE_1_FLAG;

    simulationMotorCount = 0;
    osdAnalyzeActiveElements();
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    simulationTime += 0.2e6;
    osdRefresh();
    EXPECT_EQ(0, simulationDshotRpmReads);
    displayPortTestBufferIsEmpty();

    simulationMotorCount = 2;
    simulationDshotRpm[0] = 999;
    simulationDshotRpm[1] = 60000;
    osdAnalyzeActiveElements();
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    for (int i = 0; i < 10; i++) {
        simulationTime += 0.2e6;
        osdRefresh();
    }
    displayPortTestBufferSubstring(5, 2, "999");
    displayPortTestBufferSubstring(5, 3, "60000");
    displayPortTestBufferSubstring(15, 2, "16");
    displayPortTestBufferSubstring(15, 3, "1000");

    simulationDshotRpm[0] = 9;
    simulationDshotRpm[1] = 9800;
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    for (int i = 0; i < 10; i++) {
        simulationTime += 0.2e6;
        osdRefresh();
    }
#if ENABLE_OSD_ELEMENT_ALIGNMENT
    displayPortTestBufferSubstring(5, 2, "  9");
    displayPortTestBufferSubstring(15, 2, " 0");
    displayPortTestBufferSubstring(15, 3, " 163");
#else
    displayPortTestBufferSubstring(5, 2, "9");
    displayPortTestBufferSubstring(15, 2, "0");
    displayPortTestBufferSubstring(15, 3, "163");
#endif
#if ENABLE_OSD_ELEMENT_ALIGNMENT
    displayPortTestBufferSubstring(5, 3, " 9800");
#else
    displayPortTestBufferSubstring(5, 3, "9800");
#endif

    useDshotTelemetry = false;
    simulationMotorCount = 4;
    osdElementConfigMutable()->item_pos[OSD_ESC_RPM] = 0;
    osdElementConfigMutable()->item_pos[OSD_ESC_RPM_FREQ] = 0;
    osdAnalyzeActiveElements();
}
#endif // USE_DSHOT_TELEMETRY

#if ENABLE_OSD_ELEMENT_ALIGNMENT
TEST_F(OsdTest, BackgroundLayerKeepsAlignedNamesAndGraphicPartsAcrossFrames)
{
    osdInit(&testDisplayPort, OSD_DISPLAYPORT_DEVICE_AUTO);
    osdRefresh();

    struct Background {
        char cells[UNITTEST_DISPLAYPORT_BUFFER_LEN];
        uint8_t writes[UNITTEST_DISPLAYPORT_BUFFER_LEN];
        bool selected;
    } background = {};
    displayPortVTable_t layers = testDisplayPortVTable;
    layers.layerSelect = [](displayPort_t *port, displayPortLayer_e layer) {
        auto *bg = static_cast<Background *>(port->device);
        bg->selected = layer == DISPLAYPORT_LAYER_BACKGROUND;
        if (!bg->selected) {
            memcpy(bg->cells, testDisplayPortBuffer, sizeof(bg->cells));
        }
        return true;
    };
    layers.writeString = [](displayPort_t *port, uint8_t x, uint8_t y, uint8_t attr, const char *text) {
        auto *bg = static_cast<Background *>(port->device);
        if (bg->selected) {
            for (unsigned i = 0; text[i]; i++) {
                bg->writes[y * port->cols + x + i]++;
            }
        }
        return displayPortTestWriteString(port, x, y, attr, text);
    };
    displayPort_t port = testDisplayPort;
    port.vTable = &layers;
    port.device = &background;

    const pilotConfig_t savedPilot = *pilotConfig();
    strcpy(pilotConfigMutable()->craftName, "Zephyr");
    strcpy(pilotConfigMutable()->pilotName, "Ada");
    osdSetElementAlignment(osdConfigMutable(), OSD_CRAFT_NAME, OSD_ALIGN_RIGHT);
    osdSetElementAlignment(osdConfigMutable(), OSD_PILOT_NAME, OSD_ALIGN_CENTER);
    osdConfigMutable()->camera_frame_width = 7;
    osdConfigMutable()->overlay_radio_mode = 2;
    osdElementConfigMutable()->item_pos[OSD_CRAFT_NAME] = OSD_POS(29, 0) | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_PILOT_NAME] = OSD_POS(14, 1) | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_CAMERA_FRAME] = OSD_POS(10, 3) | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_STICK_OVERLAY_LEFT] = OSD_POS(3, 7) | OSD_PROFILE_1_FLAG;
    osdElementsInit(true);
    osdAddActiveElements();
    for (const int height : {2, 3}) {
        background = {};
        osdConfigMutable()->camera_frame_height = height;
        osdDrawActiveElementsBackground(&port);
        EXPECT_FALSE(osdIsRenderPending());
        displayPortTestBufferSubstring(15, 2 + height, "%c%c", SYM_STICK_OVERLAY_HORIZONTAL, SYM_STICK_OVERLAY_CENTER);

        // These items do not overlap. Each visible cell must be written exactly once.
        for (int i = 0; i < UNITTEST_DISPLAYPORT_BUFFER_LEN; i++) {
            EXPECT_EQ((background.cells[i] == ' ') ? 0 : 1, background.writes[i]) << "cell " << i;
        }
    }

    for (int frame = 0; frame < 2; frame++) {
        memcpy(testDisplayPortBuffer, background.cells, sizeof(background.cells));
        bool more;
        do {
            more = osdDrawNextActiveElement(&port);
            while (osdDisplayActiveElement()) {}
        } while (more);

        displayPortTestBufferSubstring(24, 0, "ZEPHYR");
        displayPortTestBufferSubstring(13, 1, "ADA");
        displayPortTestBufferSubstring(10, 3, "%c%c", SYM_STICK_OVERLAY_CENTER, SYM_STICK_OVERLAY_HORIZONTAL);
        displayPortTestBufferSubstring(10, 4, "%c     %c", SYM_STICK_OVERLAY_VERTICAL, SYM_STICK_OVERLAY_VERTICAL);
        displayPortTestBufferSubstring(15, 5, "%c%c", SYM_STICK_OVERLAY_HORIZONTAL, SYM_STICK_OVERLAY_CENTER);
        displayPortTestBufferSubstring(6, 8, "%c", SYM_STICK_OVERLAY_VERTICAL);
        displayPortTestBufferSubstring(5, 9, "%c%c%c",
            SYM_STICK_OVERLAY_HORIZONTAL, SYM_STICK_OVERLAY_SPRITE_MID, SYM_STICK_OVERLAY_HORIZONTAL);
    }

    *pilotConfigMutable() = savedPilot;
    osdElementsInit(false);
}

TEST_F(OsdTest, TextAlignmentKeepsFrameAndStickPartsTogether)
{
    osdInit(&testDisplayPort, OSD_DISPLAYPORT_DEVICE_AUTO);
    osdRefresh();
    simulationTime += 4e6;

    osdConfigMutable()->camera_frame_width = 7;
    osdConfigMutable()->camera_frame_height = 3;
    osdConfigMutable()->overlay_radio_mode = 2;
    osdElementConfigMutable()->item_pos[OSD_CAMERA_FRAME] = OSD_POS(10, 1) | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_STICK_OVERLAY_LEFT] = OSD_POS(3, 6) | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_STICK_OVERLAY_RIGHT] = OSD_POS(21, 6) | OSD_PROFILE_1_FLAG;
    osdAnalyzeActiveElements();

    for (const auto alignment : {OSD_ALIGN_LEFT, OSD_ALIGN_CENTER, OSD_ALIGN_RIGHT}) {
        osdSetElementAlignment(osdConfigMutable(), OSD_CAMERA_FRAME, alignment);
        osdSetElementAlignment(osdConfigMutable(), OSD_STICK_OVERLAY_LEFT, alignment);
        osdSetElementAlignment(osdConfigMutable(), OSD_STICK_OVERLAY_RIGHT, alignment);
        osdRefresh();

        displayPortTestBufferSubstring(10, 1, "%c%c", SYM_STICK_OVERLAY_CENTER, SYM_STICK_OVERLAY_HORIZONTAL);
        displayPortTestBufferSubstring(10, 2, "%c     %c", SYM_STICK_OVERLAY_VERTICAL, SYM_STICK_OVERLAY_VERTICAL);
        displayPortTestBufferSubstring(15, 3, "%c%c", SYM_STICK_OVERLAY_HORIZONTAL, SYM_STICK_OVERLAY_CENTER);
        for (const int center : {6, 24}) {
            displayPortTestBufferSubstring(center, 7, "%c", SYM_STICK_OVERLAY_VERTICAL);
            displayPortTestBufferSubstring(center - 1, 8, "%c%c%c",
                SYM_STICK_OVERLAY_HORIZONTAL, SYM_STICK_OVERLAY_SPRITE_MID, SYM_STICK_OVERLAY_HORIZONTAL);
        }
    }
}

TEST_F(OsdTest, HorizonClipsNegativeOffsetsWithoutWrapping)
{
    osdInit(&testDisplayPort, OSD_DISPLAYPORT_DEVICE_AUTO);
    osdRefresh();
    simulationTime += 4e6;

    const bool hadAcc = sensors(SENSOR_ACC);
    sensorsSet(SENSOR_ACC);
    osdElementConfigMutable()->item_pos[OSD_ARTIFICIAL_HORIZON] = OSD_POS(1, 0) | OSD_PROFILE_1_FLAG;
    osdAnalyzeActiveElements();

    for (const auto alignment : {OSD_ALIGN_LEFT, OSD_ALIGN_CENTER, OSD_ALIGN_RIGHT}) {
        osdSetElementAlignment(osdConfigMutable(), OSD_ARTIFICIAL_HORIZON, alignment);
        osdRefresh();

        // At level attitude, only columns 0 to 5 of the nine-cell horizon are visible.
        for (int i = 0; i < UNITTEST_DISPLAYPORT_BUFFER_LEN; i++) {
            const int x = i - 4 * UNITTEST_DISPLAYPORT_COLS;
            const char expected = (x >= 0 && x <= 5) ? SYM_AH_BAR9_5 : ' ';
            EXPECT_EQ(expected, testDisplayPortBuffer[i]) << "cell " << i;
        }
    }
    if (!hadAcc) {
        sensorsClear(SENSOR_ACC);
    }
}

TEST_F(OsdTest, TextAnchorsTakePrecedenceOverNativeInstrumentDrawing)
{
    osdInit(&testDisplayPort, OSD_DISPLAYPORT_DEVICE_AUTO);
    osdRefresh();
    simulationTime += 4e6;

    // A pixel display can draw its own instruments at the position supplied by the OSD.
    displayPortVTable_t nativePort = testDisplayPortVTable;
    nativePort.drawOsdItem = [](displayPort_t *port, uint8_t x, uint8_t y, uint8_t item, bool) {
        if (item != OSD_ALTITUDE && item != OSD_COMPASS_BAR) {
            return false;
        }
        displayWriteChar(port, x, y, DISPLAYPORT_SEVERITY_NORMAL, '#');
        return true;
    };
    testDisplayPort.vTable = &nativePort;
    const bool hadBaro = sensors(SENSOR_BARO);
    sensorsSet(SENSOR_BARO);
    simulationAltitude = 4250;
    osdConfigMutable()->units = UNIT_METRIC;
    osdElementConfigMutable()->item_pos[OSD_ALTITUDE] = OSD_POS(29, 2) | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_COMPASS_BAR] = OSD_POS(15, 3) | OSD_PROFILE_1_FLAG;
    osdAnalyzeActiveElements();
    osdRefresh();
    displayPortTestBufferSubstring(29, 2, "#");
    displayPortTestBufferSubstring(15, 3, "#");

    osdSetElementAlignment(osdConfigMutable(), OSD_ALTITUDE, OSD_ALIGN_RIGHT);
    osdSetElementAlignment(osdConfigMutable(), OSD_COMPASS_BAR, OSD_ALIGN_CENTER);
    osdRefresh();
    displayPortTestBufferSubstring(24, 2, "%c42.5%c", SYM_ALTITUDE, SYM_M);
    displayPortTestBufferSubstring(15, 3, "%c", SYM_HEADING_N);
    testDisplayPort.vTable = &testDisplayPortVTable;
    if (!hadBaro) {
        sensorsClear(SENSOR_BARO);
    }
}

TEST_F(OsdTest, RightAlignedSerialTextUsesLogicalWidth)
{
    osdInit(&testDisplayPort, OSD_DISPLAYPORT_DEVICE_AUTO);
    osdRefresh();
    simulationTime += 4e6;

    const auto previousCanvasCols = osdConfig()->canvas_cols;
    const auto previousCanvasRows = osdConfig()->canvas_rows;
    const auto previousSendChanges = displayPortProfileMsp()->sendChanges;

    osdConfigMutable()->canvas_cols = OSD_HD_COLS;
    osdConfigMutable()->canvas_rows = OSD_HD_ROWS;
    osdSetElementAlignment(osdConfigMutable(), OSD_CUSTOM_SERIAL_TEXT, OSD_ALIGN_RIGHT);
    osdElementConfigMutable()->item_pos[OSD_CUSTOM_SERIAL_TEXT] = OSD_POS(52, 0) | OSD_PROFILE_1_FLAG;
    osdAnalyzeActiveElements();

    // Direct MSP writes are limited to one packet.
    displayPortProfileMspMutable()->sendChanges = false;
    displayPort_t *msp = displayPortMspInit();
    osdAnalyzeActiveElements();
    mspTextColumn = 0;
    mspTextLength = 0;
    memset(mspTextBuffer, ' ', sizeof(mspTextBuffer));
    osdDrawNextActiveElement(msp);
    osdDisplayActiveElement();
    EXPECT_EQ(30, msp->maxStringLength);
    EXPECT_EQ(30, mspTextLength);
    EXPECT_EQ(23, mspTextColumn);
    EXPECT_EQ(0, memcmp(mspTextBuffer + 23, "123456789012345678901234567890", 30));

    // Chunked MSP writes can cover the full logical canvas width.
    displayPortProfileMspMutable()->sendChanges = true;
    msp = displayPortMspInit();
    osdAnalyzeActiveElements();
    mspTextColumn = 0;
    mspTextLength = 0;
    memset(mspTextBuffer, ' ', sizeof(mspTextBuffer));
    osdDrawNextActiveElement(msp);
    osdDisplayActiveElement();
    EXPECT_EQ(OSD_HD_COLS, msp->maxStringLength);
    EXPECT_EQ(31, mspTextLength);
    EXPECT_EQ(22, mspTextColumn);
    EXPECT_EQ(0, memcmp(mspTextBuffer + 22, "123456789012345678901234567890X", 31));

    // The limit follows canvas-size and sendChanges changes after initialization.
    osdConfigMutable()->canvas_cols = UNITTEST_DISPLAYPORT_COLS;
    msp = displayPortMspInit();
    EXPECT_EQ(UNITTEST_DISPLAYPORT_COLS, msp->maxStringLength);
    osdConfigMutable()->canvas_cols = OSD_HD_COLS;
    displayPortProfileMspMutable()->sendChanges = false;
    msp = displayPortMspInit();
    EXPECT_EQ(30, msp->maxStringLength);

    displayPortProfileMspMutable()->sendChanges = previousSendChanges;
    osdConfigMutable()->canvas_cols = previousCanvasCols;
    osdConfigMutable()->canvas_rows = previousCanvasRows;
}

TEST_F(OsdTest, DebugFieldsShareOnlyTheSpareCells)
{
    osdInit(&testDisplayPort, OSD_DISPLAYPORT_DEVICE_AUTO);
    osdRefresh();
    simulationTime += 4e6;
    osdElementConfigMutable()->item_pos[OSD_DEBUG] = OSD_POS(29, 0) | OSD_PROFILE_1_FLAG;
    osdSetElementAlignment(osdConfigMutable(), OSD_DEBUG, OSD_ALIGN_RIGHT);
    osdAnalyzeActiveElements();

    // Four negative five-digit numbers would take 31 cells. Only three can grow on this display.
    debug[0] = -10000;
    debug[1] = -20000;
    debug[2] = -30000;
    debug[3] = 4;
    osdRefresh();
    displayPortTestBufferSubstring(0, 0, "DBG -10000 -20000 -30000     4");

    debug[0] = 1;
    debug[1] = 2;
    debug[2] = 3;
    debug[3] = -12345;
    osdRefresh();
    displayPortTestBufferSubstring(0, 0, "DBG %6d %6d %5d %5d", 1, 2, 3, -12345);
    memset(debug, 0, sizeof(debug));
}

TEST_F(OsdTest, RssiDbmHoldsItsWidestSignedValueUntilArming)
{
    for (const auto alignment : {OSD_ALIGN_LEFT, OSD_ALIGN_CENTER, OSD_ALIGN_RIGHT}) {
        SCOPED_TRACE(alignment);
        osdInit(&testDisplayPort, OSD_DISPLAYPORT_DEVICE_AUTO);
        osdRefresh();
        simulationTime += 4e6;
        osdElementConfigMutable()->item_pos[OSD_RSSI_DBM_VALUE] = OSD_POS(15, 2) | OSD_PROFILE_1_FLAG;
        osdSetElementAlignment(osdConfigMutable(), OSD_RSSI_DBM_VALUE, alignment);
        osdAnalyzeActiveElements();
        const int narrow = alignment == OSD_ALIGN_LEFT ? 15 : alignment == OSD_ALIGN_CENTER ? 13 : 12;
        const int wide = alignment == OSD_ALIGN_RIGHT ? 11 : narrow;

        simulationRssiDbm = -99;
        osdRefresh();
        displayPortTestBufferSubstring(narrow, 2, "%c-99", SYM_RSSI);
        simulationRssiDbm = -100;
        osdRefresh();
        displayPortTestBufferSubstring(wide, 2, "%c-100", SYM_RSSI);
        simulationRssiDbm = -99;
        osdAnalyzeActiveElements();
        osdRefresh();
        displayPortTestBufferSubstring(wide, 2, "%c -99", SYM_RSSI);
        simulationRssiDbm = -100;
        osdRefresh();
        displayPortTestBufferSubstring(wide, 2, "%c-100", SYM_RSSI);

        simulationRssiDbm = -99;
        doTestArm(false);
        displayPortTestBufferSubstring(narrow, 2, "%c-99", SYM_RSSI);
        doTestDisarm();
    }
}

TEST_F(OsdTest, PeakPaddingDoesNotHideTheReadingAtTheRightEdge)
{
    osdInit(&testDisplayPort, OSD_DISPLAYPORT_DEVICE_AUTO);
    osdRefresh();
    simulationTime += 4e6;
    osdElementConfigMutable()->item_pos[OSD_RSSI_DBM_VALUE] = OSD_POS(5, 2) | OSD_PROFILE_1_FLAG;
    osdAnalyzeActiveElements();
    simulationRssiDbm = -100;
    osdRefresh();
    displayPortTestBufferSubstring(5, 2, "%c-100", SYM_RSSI);

    osdElementConfigMutable()->item_pos[OSD_RSSI_DBM_VALUE] = OSD_POS(26, 2) | OSD_PROFILE_1_FLAG;
    simulationRssiDbm = -99;
    osdRefresh();
    displayPortTestBufferSubstring(26, 2, "%c-99 ", SYM_RSSI);
}

TEST_F(OsdTest, RightAlignedAltitudeKeepsUnitInPlace)
{
    osdInit(&testDisplayPort, OSD_DISPLAYPORT_DEVICE_AUTO);
    osdRefresh();
    simulationTime += 4e6; // Skip the splash screen.

    sensorsSet(SENSOR_BARO);
    osdConfigMutable()->units = UNIT_METRIC;
    osdSetElementAlignment(osdConfigMutable(), OSD_ALTITUDE, OSD_ALIGN_RIGHT);
    osdElementConfigMutable()->item_pos[OSD_ALTITUDE] = OSD_POS(29, 7) | OSD_PROFILE_1_FLAG;
    osdAnalyzeActiveElements();

    simulationAltitude = 950;
    osdRefresh();
    displayPortTestBufferSubstring(23, 7, "  %c9.5%c", SYM_ALTITUDE, SYM_M);

    simulationAltitude = 4250;
    osdRefresh();
    displayPortTestBufferSubstring(23, 7, " %c42.5%c", SYM_ALTITUDE, SYM_M);

    simulationAltitude = 12350;
    osdRefresh();
    displayPortTestBufferSubstring(23, 7, "%c123.5%c", SYM_ALTITUDE, SYM_M);

    simulationAltitude = -12350;
    osdRefresh();
    displayPortTestBufferSubstring(22, 7, "%c-123.5%c", SYM_ALTITUDE, SYM_M);

    simulationAltitude = 950;
    osdRefresh();
    displayPortTestBufferSubstring(22, 7, "%c   9.5%c", SYM_ALTITUDE, SYM_M);

    // The start of the readout must not wrap past column zero.
    osdElementConfigMutable()->item_pos[OSD_ALTITUDE] = OSD_POS(1, 7) | OSD_PROFILE_1_FLAG;
    osdRefresh();
    displayPortTestBufferSubstring(0, 7, "%c   9.5%c", SYM_ALTITUDE, SYM_M);

    // Keep the sign and all digits visible when there is not enough room to the left.
    osdElementConfigMutable()->item_pos[OSD_ALTITUDE] = OSD_POS(4, 7) | OSD_PROFILE_1_FLAG;
    simulationAltitude = -12350;
    osdRefresh();
    displayPortTestBufferSubstring(0, 7, "%c-123.5%c", SYM_ALTITUDE, SYM_M);
    simulationAltitude = 950;
    osdRefresh();
    displayPortTestBufferSubstring(0, 7, "%c   9.5%c", SYM_ALTITUDE, SYM_M);
    sensorsClear(SENSOR_BARO);
}

TEST_F(OsdTest, CenteredAltitudeClampsToCanvas)
{
    osdInit(&testDisplayPort, OSD_DISPLAYPORT_DEVICE_AUTO);
    osdRefresh();
    simulationTime += 4e6;

    sensorsSet(SENSOR_BARO);
    osdConfigMutable()->units = UNIT_METRIC;
    osdSetElementAlignment(osdConfigMutable(), OSD_ALTITUDE, OSD_ALIGN_CENTER);
    osdElementConfigMutable()->item_pos[OSD_ALTITUDE] = OSD_POS(15, 7) | OSD_PROFILE_1_FLAG;
    osdAnalyzeActiveElements();

    simulationAltitude = 950;
    osdRefresh();
    displayPortTestBufferSubstring(13, 7, "%c9.5%c", SYM_ALTITUDE, SYM_M);

    simulationAltitude = 4250;
    osdRefresh();
    displayPortTestBufferSubstring(12, 7, "%c42.5%c", SYM_ALTITUDE, SYM_M);

    osdElementConfigMutable()->item_pos[OSD_ALTITUDE] = OSD_POS(29, 7) | OSD_PROFILE_1_FLAG;
    osdRefresh();
    displayPortTestBufferSubstring(24, 7, "%c42.5%c", SYM_ALTITUDE, SYM_M);
    sensorsClear(SENSOR_BARO);
}

TEST_F(OsdTest, GpsSatellitePdopKeepsCountAndPdopWidths)
{
    osdInit(&testDisplayPort, OSD_DISPLAYPORT_DEVICE_AUTO);
    osdRefresh();
    simulationTime += 4e6;
    const auto previousState = stateFlags;
    const bool hadGps = sensors(SENSOR_GPS);
    const bool previousHealthy = simulationGpsHealthy;
    const bool previousPdop = osdConfigMutable()->gps_sats_show_pdop;
    const gpsSolutionData_t previousGps = gpsSol;

    sensorsSet(SENSOR_GPS);
    stateFlags |= GPS_FIX;
    simulationGpsHealthy = true;
    osdConfigMutable()->gps_sats_show_pdop = true;
    osdElementConfigMutable()->item_pos[OSD_GPS_SATS] = OSD_POS(2, 4) | OSD_PROFILE_1_FLAG;
    osdAnalyzeActiveElements();

    gpsSol.numSat = 12;
    gpsSol.dop.pdop = 1000;
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();
    displayPortTestBufferSubstring(2, 4, "%c%c12 10.0", SYM_SAT_L, SYM_SAT_R);

    gpsSol.numSat = 9;
    gpsSol.dop.pdop = 150;
    osdRefresh();
    displayPortTestBufferSubstring(2, 4, "%c%c 9  1.5", SYM_SAT_L, SYM_SAT_R);

    gpsSol = previousGps;
    simulationGpsHealthy = previousHealthy;
    osdConfigMutable()->gps_sats_show_pdop = previousPdop;
    stateFlags = previousState;
    if (!hadGps) {
        sensorsClear(SENSOR_GPS);
    }
}

TEST_F(OsdTest, RollPidKeepsOtherFieldsWhenFeedforwardShrinks)
{
    osdInit(&testDisplayPort, OSD_DISPLAYPORT_DEVICE_AUTO);
    osdRefresh();
    simulationTime += 4e6;
    pidProfile_t profile = {};
    pidProfile_t *previousProfile = currentPidProfile;
    currentPidProfile = &profile;
    profile.pid[PID_ROLL].P = 45;
    profile.pid[PID_ROLL].I = 80;
    profile.pid[PID_ROLL].D = 30;
    profile.d_max[PID_ROLL] = 40;
    profile.pid[PID_ROLL].F = 1000;
    osdElementConfigMutable()->item_pos[OSD_ROLL_PIDS] = OSD_POS(2, 4) | OSD_PROFILE_1_FLAG;
    osdAnalyzeActiveElements();

    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();
    displayPortTestBufferSubstring(2, 4, "ROL  45  80  30  40 1000");

    profile.pid[PID_ROLL].F = 125;
    osdRefresh();
    displayPortTestBufferSubstring(2, 4, "ROL  45  80  30  40  125");
    osdElementConfigMutable()->item_pos[OSD_ROLL_PIDS] = 0;
    osdAnalyzeActiveElements();
    currentPidProfile = previousProfile;
}

TEST_F(OsdTest, PitchKeepsItsSignCellWhenRollGrows)
{
    osdInit(&testDisplayPort, OSD_DISPLAYPORT_DEVICE_AUTO);
    osdRefresh();
    simulationTime += 4e6;
    const auto previousAttitude = attitude;
    osdElementConfigMutable()->item_pos[OSD_PITCH_ANGLE] = OSD_POS(15, 2) | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_ROLL_ANGLE] = OSD_POS(15, 3) | OSD_PROFILE_1_FLAG;
    osdSetElementAlignment(osdConfigMutable(), OSD_PITCH_ANGLE, OSD_ALIGN_RIGHT);
    osdSetElementAlignment(osdConfigMutable(), OSD_ROLL_ANGLE, OSD_ALIGN_RIGHT);
    osdAnalyzeActiveElements();

    attitude.values.pitch = 900;
    attitude.values.roll = 1000;
    osdRefresh();
    displayPortTestBufferSubstring(10, 2, "%c 90.0", SYM_PITCH);
    displayPortTestBufferSubstring(9, 3, "%c 100.0", SYM_ROLL);

    attitude.values.pitch = -5;
    attitude.values.roll = -995;
    osdRefresh();
    displayPortTestBufferSubstring(10, 2, "%c-00.5", SYM_PITCH);
    displayPortTestBufferSubstring(9, 3, "%c -99.5", SYM_ROLL);
    attitude = previousAttitude;
}

TEST_F(OsdTest, RightAlignedHomeDistanceKeepsHdAnchorAcrossUnitChange)
{
    osdInit(&testDisplayPort, OSD_DISPLAYPORT_DEVICE_AUTO);
    osdRefresh();
    simulationTime += 4e6;

    const auto previousState = stateFlags;
    const bool hadGps = sensors(SENSOR_GPS);
    sensorsSet(SENSOR_GPS);
    stateFlags |= GPS_FIX | GPS_FIX_HOME;
    testDisplayPort.cols = OSD_HD_COLS;
    osdConfigMutable()->units = UNIT_METRIC;
    osdSetElementAlignment(osdConfigMutable(), OSD_HOME_DIST, OSD_ALIGN_RIGHT);
    osdElementConfigMutable()->item_pos[OSD_HOME_DIST] = OSD_POS(52, 0) | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_FLIGHT_DIST] = OSD_POS(2, 0) | OSD_PROFILE_1_FLAG;
    osdAnalyzeActiveElements();

    GPS_distanceToHome = 999;
    GPS_distanceFlownInCm = 500;
    osdRefresh();
    displayPortTestBufferSubstring(48, 0, "%c999%c", SYM_HOMEFLAG, SYM_M);
    displayPortTestBufferSubstring(2, 0, "%c5%c", SYM_TOTAL_DISTANCE, SYM_M);

    GPS_distanceToHome = 1000;
    osdRefresh();
    displayPortTestBufferSubstring(47, 0, "%c1.00%c", SYM_HOMEFLAG, SYM_KM);

    GPS_distanceToHome = 999;
    osdRefresh();
    displayPortTestBufferSubstring(47, 0, "%c 999%c", SYM_HOMEFLAG, SYM_M);
    displayPortTestBufferSubstring(2, 0, "%c5%c", SYM_TOTAL_DISTANCE, SYM_M);

    osdSetElementAlignment(osdConfigMutable(), OSD_FLIGHT_DIST, OSD_ALIGN_CENTER);
    osdElementConfigMutable()->item_pos[OSD_FLIGHT_DIST] = OSD_POS(20, 0) | OSD_PROFILE_1_FLAG;
    GPS_distanceFlownInCm = 100000;
    osdRefresh();
    displayPortTestBufferSubstring(17, 0, "%c1.00%c", SYM_TOTAL_DISTANCE, SYM_KM);

    // Setting home to the current position can reset the counter without a new arming.
    GPS_distanceFlownInCm = 0;
    osdRefresh();
    displayPortTestBufferSubstring(17, 0, "%c   0%c", SYM_TOTAL_DISTANCE, SYM_M);
    displayPortTestBufferSubstring(47, 0, "%c 999%c", SYM_HOMEFLAG, SYM_M);

    stateFlags &= ~GPS_FIX_HOME;
    osdRefresh();
    displayPortTestBufferSubstring(47, 0, "    %c-", SYM_HOMEFLAG);
    displayPortTestBufferSubstring(19, 0, "%c-", SYM_TOTAL_DISTANCE);

    testDisplayPort.cols = UNITTEST_DISPLAYPORT_COLS;
    stateFlags = previousState;
    if (!hadGps) {
        sensorsClear(SENSOR_GPS);
    }
}
#endif // ENABLE_OSD_ELEMENT_ALIGNMENT

/*
 * Tests the core temperature OSD element.
 */
TEST_F(OsdTest, TestElementCoreTemperature)
{
    // given
    osdElementConfigMutable()->item_pos[OSD_CORE_TEMPERATURE] = OSD_POS(1, 8) | OSD_PROFILE_1_FLAG;

    osdAnalyzeActiveElements();

    // and
    osdConfigMutable()->units = UNIT_METRIC;

    // and
    simulationCoreTemperature = 0;

    // when
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(1, 8, "C%c  0%c", SYM_TEMPERATURE, SYM_C);

    // given
    simulationCoreTemperature = 33;

    // when
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(1, 8, "C%c 33%c", SYM_TEMPERATURE, SYM_C);

    // given
    osdConfigMutable()->units = UNIT_IMPERIAL;

    // when
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(1, 8, "C%c 91%c", SYM_TEMPERATURE, SYM_F);
}

/*
 * Tests the battery notifications shown on the warnings OSD element.
 */
TEST_F(OsdTest, TestElementWarningsBattery)
{
    // given
    osdElementConfigMutable()->item_pos[OSD_WARNINGS] = OSD_POS(9, 10) | OSD_PROFILE_1_FLAG;
    osdConfigMutable()->enabledWarnings = 0;  // disable all warnings
    osdWarnSetState(OSD_WARNING_BATTERY_WARNING, true);
    osdWarnSetState(OSD_WARNING_BATTERY_CRITICAL, true);
    osdWarnSetState(OSD_WARNING_BATTERY_NOT_FULL, true);

    osdAnalyzeActiveElements();

    // and
    batteryProfilesMutable(0)->vbatfullcellvoltage = 410;

    // and
    // 4S battery
    simulationBatteryCellCount = 4;

    // and
    // used battery
    simulationBatteryVoltage = ((currentBatteryProfile->vbatmaxcellvoltage - 20) * simulationBatteryCellCount) - 1;
    simulationBatteryState = BATTERY_OK;

    // when
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    // Delay as the warnings are flashing
    simulationTime += 1000000;
    simulationTime -= simulationTime % 1000000;
    osdRefresh();

    // then
    displayPortTestBufferSubstring(9, 10, "BATT < FULL");

    // given
    // full battery
    simulationBatteryVoltage = 1680;
    simulationBatteryState = BATTERY_OK;

    // when
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(9, 10, "           ");

    // given
    // low battery
    simulationBatteryVoltage = 1400;
    simulationBatteryState = BATTERY_WARNING;

    // when
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    // Delay as the warnings are flashing
    simulationTime += 1000000;
    simulationTime -= simulationTime % 1000000;
    simulationTime += 0.25e6;
    osdRefresh();

    // then
    displayPortTestBufferSubstring(9, 10, "LOW BATTERY ");

    // given
    // critical battery
    simulationBatteryVoltage = 1320;
    simulationBatteryState = BATTERY_CRITICAL;

    // when
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    // Delay as the warnings are flashing
    simulationTime += 1000000;
    simulationTime -= simulationTime % 1000000;
    simulationTime += 0.25e6;
    osdRefresh();

    // then
    displayPortTestBufferSubstring(9, 10, " LAND NOW   ");

    // given
    // full battery
    simulationBatteryVoltage = ((currentBatteryProfile->vbatmaxcellvoltage - 20) * simulationBatteryCellCount);
    simulationBatteryState = BATTERY_OK;

    // when
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(9, 10, "             ");

    // TODO
}

/*
 * Tests the time string formatting function with a series of precision settings and time values.
 */
TEST_F(OsdTest, TestFormatTimeString)
{
    char buff[OSD_ELEMENT_BUFFER_LENGTH];

    /* Seconds precision, 0 us */
    osdFormatTime(buff, OSD_TIMER_PREC_SECOND, 0);
    EXPECT_EQ(0, strcmp("00:00", buff));

    /* Seconds precision, 0.9 seconds */
    osdFormatTime(buff, OSD_TIMER_PREC_SECOND, 0.9e6);
    EXPECT_EQ(0, strcmp("00:00", buff));

    /* Seconds precision, 10 seconds */
    osdFormatTime(buff, OSD_TIMER_PREC_SECOND, 10e6);
    EXPECT_EQ(0, strcmp("00:10", buff));

    /* Seconds precision, 1 minute */
    osdFormatTime(buff, OSD_TIMER_PREC_SECOND, 60e6);
    EXPECT_EQ(0, strcmp("01:00", buff));

    /* Seconds precision, 1 minute 59 seconds */
    osdFormatTime(buff, OSD_TIMER_PREC_SECOND, 119e6);
    EXPECT_EQ(0, strcmp("01:59", buff));

    /* Hundredths precision, 0 us */
    osdFormatTime(buff, OSD_TIMER_PREC_HUNDREDTHS, 0);
    EXPECT_EQ(0, strcmp("00:00.00", buff));

    /* Hundredths precision, 10 milliseconds (one 100th of a second) */
    osdFormatTime(buff, OSD_TIMER_PREC_HUNDREDTHS, 10e3);
    EXPECT_EQ(0, strcmp("00:00.01", buff));

    /* Hundredths precision, 0.9 seconds */
    osdFormatTime(buff, OSD_TIMER_PREC_HUNDREDTHS, 0.9e6);
    EXPECT_EQ(0, strcmp("00:00.90", buff));

    /* Hundredths precision, 10 seconds */
    osdFormatTime(buff, OSD_TIMER_PREC_HUNDREDTHS, 10e6);
    EXPECT_EQ(0, strcmp("00:10.00", buff));

    /* Hundredths precision, 1 minute */
    osdFormatTime(buff, OSD_TIMER_PREC_HUNDREDTHS, 60e6);
    EXPECT_EQ(0, strcmp("01:00.00", buff));

    /* Hundredths precision, 1 minute 59 seconds */
    osdFormatTime(buff, OSD_TIMER_PREC_HUNDREDTHS, 119e6);
    EXPECT_EQ(0, strcmp("01:59.00", buff));
}

TEST_F(OsdTest, TestConvertTemperatureUnits)
{
    /* In Celsius */
    osdConfigMutable()->units = UNIT_METRIC;
    EXPECT_EQ(osdConvertTemperatureToSelectedUnit(40), 40);

    /* In Fahrenheit */
    osdConfigMutable()->units = UNIT_IMPERIAL;
    EXPECT_EQ(osdConvertTemperatureToSelectedUnit(40), 104);

    /* In Fahrenheit with rounding */
    osdConfigMutable()->units = UNIT_IMPERIAL;
    EXPECT_EQ(osdConvertTemperatureToSelectedUnit(41), 106);
}

TEST_F(OsdTest, TestElementEfficiencyUnits)
{
    // given
    osdAnalyzeActiveElements();
    doTestArm();
    osdElementConfigMutable()->item_pos[OSD_EFFICIENCY] = OSD_POS(1, 8) | OSD_PROFILE_1_FLAG;
    sensorsSet(SENSOR_GPS);
    const uint8_t originalStateFlags = stateFlags;
    ENABLE_STATE(GPS_FIX);
    gpsSol.groundSpeed = 1000; // 10 m/s
    simulationBatteryAmperage = 360; // 3.6 A

    const uint8_t originalUnits = osdConfig()->units;
    const struct {
        unit_e units;
        int efficiency;
        char symbol;
    } cases[] = {
        { UNIT_METRIC, 100, SYM_KM },
        { UNIT_BRITISH, 100, SYM_KM },
        { UNIT_IMPERIAL, 164, SYM_MILES },
    };

    for (const auto &testCase : cases) {
        // when
        osdConfigMutable()->units = testCase.units;
        osdElementsInit(false);
        osdAnalyzeActiveElements();
        displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
        // Let the efficiency filter settle at a constant speed and current.
        for (int i = 0; i < 100; i++) {
            osdRefresh();
        }

        // then
        displayPortTestBufferSubstring(1, 8, "%4d%c/%c", testCase.efficiency, SYM_MAH, testCase.symbol);
    }

    stateFlags = originalStateFlags;
    osdConfigMutable()->units = originalUnits;
}

TEST_F(OsdTest, TestGpsElements)
{
    // given
    osdElementConfigMutable()->item_pos[OSD_GPS_SATS] = OSD_POS(2, 4) | OSD_PROFILE_1_FLAG;

    sensorsSet(SENSOR_GPS);
    osdAnalyzeActiveElements();

    // when
    simulationGpsHealthy = false;
    gpsSol.numSat = 0;

    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    // Sat indicator should blink and show "NC"
    simulationTime += 1000000;
    simulationTime -= simulationTime % 1000000;
    timeUs_t startTime = simulationTime;
    for (int i = 0; i < 15; i++) {
        // Blinking should happen at 2Hz
        simulationTime = startTime + i*0.25e6;
        osdRefresh();

        if (i % 2 == 1) {
            displayPortTestBufferSubstring(2, 4, "%c%cNC", SYM_SAT_L, SYM_SAT_R);
        } else {
            displayPortTestBufferIsEmpty();
        }
    }

    // when
    simulationGpsHealthy = true;
    gpsSol.numSat = 0;

    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    // Sat indicator should blink and show "0"
    simulationTime += 1000000;
    simulationTime -= simulationTime % 1000000;
    startTime = simulationTime;
    for (int i = 0; i < 15; i++) {
        // Blinking should happen at 2Hz
        simulationTime = startTime + i*0.25e6;
        osdRefresh();

        if (i % 2 == 1) {
            displayPortTestBufferSubstring(2, 4, "%c%c 0", SYM_SAT_L, SYM_SAT_R);
        } else {
            displayPortTestBufferIsEmpty();
        }
    }

    // when
    simulationGpsHealthy = true;
    gpsSol.numSat = 10;

    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    // Sat indicator should show "10" without flashing
    for (int i = 0; i < 15; i++) {
        // Blinking should happen at 2Hz
        simulationTime += 0.2e6;
        osdRefresh();

        displayPortTestBufferSubstring(2, 4, "%c%c10", SYM_SAT_L, SYM_SAT_R);
    }
}

TEST_F(OsdTest, TestHdPositioning)
{
    // given
    // Try to round-trip the OSD_POS macro with an "HD location"
    osdElementConfigMutable()->item_pos[OSD_RSSI_VALUE] = OSD_POS(53, 0) | OSD_PROFILE_1_FLAG;
    osdConfigMutable()->rssi_alarm = 0;
    // Also try to round-trip a raw value matching one generated by the Configurator.
    osdElementConfigMutable()->item_pos[OSD_CURRENT_DRAW] = 3125 | OSD_PROFILE_1_FLAG;

    osdAnalyzeActiveElements();

    // when
    simulationBatteryAmperage = 0;
    rssi = 1024;

    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(53, 0, "%c99", SYM_RSSI);
    displayPortTestBufferSubstring(53, 1, "  0.00%c", SYM_AMP);
}

TEST_F(OsdTest, TestBatteryUsageCapacityZero)
{
    batteryProfilesMutable(0)->batteryCapacity = 0;
    osdConfigMutable()->cap_alarm = 0;

    // TYPE 3
    osdElementConfigMutable()->item_pos[OSD_MAIN_BATT_USAGE] =
        OSD_POS(2, 1) | OSD_PROFILE_1_FLAG | (OSD_ELEMENT_TYPE_3 << 14);
    osdAnalyzeActiveElements();
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    simulationBatteryPercentage = 0;
    osdRefresh();
    displayPortTestBufferSubstring(2, 1, "%c0%%", SYM_MAH);
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    simulationBatteryPercentage = 42;
    osdRefresh();
    displayPortTestBufferSubstring(2, 1, "%c42%%", SYM_MAH);
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    simulationBatteryPercentage = 100;
    osdRefresh();
    displayPortTestBufferSubstring(2, 1, "%c100%%", SYM_MAH);

    // TYPE 4
    osdElementConfigMutable()->item_pos[OSD_MAIN_BATT_USAGE] =
        OSD_POS(2, 1) | OSD_PROFILE_1_FLAG | (OSD_ELEMENT_TYPE_4 << 14);
    osdAnalyzeActiveElements();
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    simulationBatteryPercentage = 0;
    osdRefresh();
    displayPortTestBufferSubstring(2, 1, "%c100%%", SYM_MAH);
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    simulationBatteryPercentage = 42;
    osdRefresh();
#if ENABLE_OSD_ELEMENT_ALIGNMENT
    displayPortTestBufferSubstring(2, 1, "%c 58%%", SYM_MAH);
#else
    displayPortTestBufferSubstring(2, 1, "%c58%%", SYM_MAH);
#endif
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    simulationBatteryPercentage = 100;
    osdRefresh();
#if ENABLE_OSD_ELEMENT_ALIGNMENT
    displayPortTestBufferSubstring(2, 1, "%c  0%%", SYM_MAH);
#else
    displayPortTestBufferSubstring(2, 1, "%c0%%", SYM_MAH);
#endif

    // TYPE 1
    osdElementConfigMutable()->item_pos[OSD_MAIN_BATT_USAGE] =
        OSD_POS(2, 1) | OSD_PROFILE_1_FLAG | (OSD_ELEMENT_TYPE_1 << 14);
    osdAnalyzeActiveElements();
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    simulationBatteryPercentage = 0;
    osdRefresh();
    displayPortTestBufferSubstring(2, 1,
        "%c%c%c%c%c%c%c%c%c%c%c%c",
        SYM_PB_START,
        SYM_PB_EMPTY,
        SYM_PB_EMPTY,
        SYM_PB_EMPTY,
        SYM_PB_EMPTY,
        SYM_PB_EMPTY,
        SYM_PB_EMPTY,
        SYM_PB_EMPTY,
        SYM_PB_EMPTY,
        SYM_PB_EMPTY,
        SYM_PB_EMPTY,
        SYM_PB_EMPTY);
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    simulationBatteryPercentage = 42;
    osdRefresh();
    displayPortTestBufferSubstring(2, 1,
        "%c%c%c%c%c%c%c%c%c%c%c%c",
        SYM_PB_START,
        SYM_PB_FULL,
        SYM_PB_FULL,
        SYM_PB_FULL,
        SYM_PB_FULL,
        SYM_PB_FULL,
        SYM_PB_END,
        SYM_PB_EMPTY,
        SYM_PB_EMPTY,
        SYM_PB_EMPTY,
        SYM_PB_EMPTY,
        SYM_PB_EMPTY);
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    simulationBatteryPercentage = 100;
    osdRefresh();
    displayPortTestBufferSubstring(2, 1,
        "%c%c%c%c%c%c%c%c%c%c%c%c",
        SYM_PB_START,
        SYM_PB_FULL,
        SYM_PB_FULL,
        SYM_PB_FULL,
        SYM_PB_FULL,
        SYM_PB_FULL,
        SYM_PB_FULL,
        SYM_PB_FULL,
        SYM_PB_FULL,
        SYM_PB_FULL,
        SYM_PB_FULL,
        SYM_PB_FULL);

    // TYPE 2
    osdElementConfigMutable()->item_pos[OSD_MAIN_BATT_USAGE] =
        OSD_POS(2, 1) | OSD_PROFILE_1_FLAG | (OSD_ELEMENT_TYPE_2 << 14);
    osdAnalyzeActiveElements();
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    simulationBatteryPercentage = 0;
    osdRefresh();
    displayPortTestBufferSubstring(2, 1,
        "%c%c%c%c%c%c%c%c%c%c%c%c",
        SYM_PB_START,
        SYM_PB_FULL,
        SYM_PB_FULL,
        SYM_PB_FULL,
        SYM_PB_FULL,
        SYM_PB_FULL,
        SYM_PB_FULL,
        SYM_PB_FULL,
        SYM_PB_FULL,
        SYM_PB_FULL,
        SYM_PB_FULL,
        SYM_PB_FULL);
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    simulationBatteryPercentage = 42;
    osdRefresh();
    displayPortTestBufferSubstring(2, 1,
        "%c%c%c%c%c%c%c%c%c%c%c%c",
        SYM_PB_START,
        SYM_PB_FULL,
        SYM_PB_FULL,
        SYM_PB_FULL,
        SYM_PB_FULL,
        SYM_PB_FULL,
        SYM_PB_FULL,
        SYM_PB_HALF,
        SYM_PB_EMPTY,
        SYM_PB_EMPTY,
        SYM_PB_EMPTY,
        SYM_PB_EMPTY);
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    simulationBatteryPercentage = 100;
    osdRefresh();
    displayPortTestBufferSubstring(2, 1,
        "%c%c%c%c%c%c%c%c%c%c%c%c",
        SYM_PB_START,
        SYM_PB_EMPTY,
        SYM_PB_EMPTY,
        SYM_PB_EMPTY,
        SYM_PB_EMPTY,
        SYM_PB_EMPTY,
        SYM_PB_EMPTY,
        SYM_PB_EMPTY,
        SYM_PB_EMPTY,
        SYM_PB_EMPTY,
        SYM_PB_EMPTY,
        SYM_PB_EMPTY);

    // ATTR
    simulationMahDrawn = 999999;
    simulationBatteryState = BATTERY_OK;
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();
    displayPortTestBufferAttrNoBits(2, 1, DISPLAYPORT_SEVERITY_WARNING | DISPLAYPORT_SEVERITY_CRITICAL);
    simulationBatteryState = BATTERY_WARNING;
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();
    displayPortTestBufferAttrBits(2, 1, DISPLAYPORT_SEVERITY_WARNING);
    simulationBatteryState = BATTERY_CRITICAL;
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();
    displayPortTestBufferAttrBits(2, 1, DISPLAYPORT_SEVERITY_CRITICAL);
}

TEST_F(OsdTest, TestAslAltitudeElements)
{
    // given
    sensorsSet(SENSOR_GPS);
    ENABLE_STATE(GPS_FIX);
    osdElementConfigMutable()->item_pos[OSD_ALTITUDE] = OSD_POS(3, 7) | (OSD_ELEMENT_TYPE_3 << 14) |
                                                        OSD_PROFILE_1_FLAG;
    osdConfigMutable()->units = UNIT_METRIC;
    osdAnalyzeActiveElements();

    // when NORMAL
    aslSimulationState = ALTITUDE_ASL_NORMAL;
    simulationAltitude = 1000;
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(3, 7, "%c10.0%c", SYM_ALTITUDE, SYM_M);

    // when ESTIMATED
    aslSimulationState = ALTITUDE_ASL_ESTIMATED;
    simulationAltitude = 2000;
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(3, 7, "%c20.0%cE", SYM_ALTITUDE, SYM_M);

    // when RELATIVE
    aslSimulationState = ALTITUDE_ASL_RELATIVE;
    simulationAltitude = 3000;
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(3, 7, "%c30.0%cR", SYM_ALTITUDE, SYM_M);

    // when FAULT
    aslSimulationState = ALTITUDE_ASL_FAULT;
    simulationAltitude = 0;
    displayClearScreen(&testDisplayPort, DISPLAY_CLEAR_WAIT);
    osdRefresh();

    // then
    displayPortTestBufferSubstring(3, 7, " ");
}

TEST_F(OsdTest, AslAltitudeStateLetterDoesNotMoveTheReading)
{
    osdInit(&testDisplayPort, OSD_DISPLAYPORT_DEVICE_AUTO);
    osdRefresh();
    simulationTime += 4e6;

    const auto previousState = stateFlags;
    const bool hadGps = sensors(SENSOR_GPS);
    const auto previousAslState = aslSimulationState;
    sensorsSet(SENSOR_GPS);
    stateFlags |= GPS_FIX;
    osdConfigMutable()->units = UNIT_METRIC;
    osdElementConfigMutable()->item_pos[OSD_ALTITUDE] = OSD_POS(20, 7) | (OSD_ELEMENT_TYPE_3 << 14) | OSD_PROFILE_1_FLAG;
    osdAnalyzeActiveElements();

    simulationAltitude = 1000;
    aslSimulationState = ALTITUDE_ASL_NORMAL;
    osdRefresh();
    displayPortTestBufferSubstring(20, 7, "%c10.0%c", SYM_ALTITUDE, SYM_M);

    aslSimulationState = ALTITUDE_ASL_ESTIMATED;
    osdRefresh();
    displayPortTestBufferSubstring(20, 7, "%c10.0%cE", SYM_ALTITUDE, SYM_M);

    aslSimulationState = ALTITUDE_ASL_RELATIVE;
    osdRefresh();
    displayPortTestBufferSubstring(20, 7, "%c10.0%cR", SYM_ALTITUDE, SYM_M);

    aslSimulationState = ALTITUDE_ASL_NORMAL;
    osdRefresh();
    displayPortTestBufferSubstring(20, 7, "%c10.0%c ", SYM_ALTITUDE, SYM_M);

    // At the right edge, the number gets the last spare cell.
    osdElementConfigMutable()->item_pos[OSD_ALTITUDE] = OSD_POS(24, 7) | (OSD_ELEMENT_TYPE_3 << 14) | OSD_PROFILE_1_FLAG;
    simulationAltitude = 950;
    osdRefresh();
#if ENABLE_OSD_ELEMENT_ALIGNMENT
    displayPortTestBufferSubstring(24, 7, "%c 9.5%c", SYM_ALTITUDE, SYM_M);

    // The unit also stays in its column with the Right anchor.
    osdSetElementAlignment(osdConfigMutable(), OSD_ALTITUDE, OSD_ALIGN_RIGHT);
    osdElementConfigMutable()->item_pos[OSD_ALTITUDE] = OSD_POS(20, 7) | (OSD_ELEMENT_TYPE_3 << 14) | OSD_PROFILE_1_FLAG;
    simulationAltitude = 1000;
    osdRefresh();
    displayPortTestBufferSubstring(14, 7, "%c10.0%c ", SYM_ALTITUDE, SYM_M);

    aslSimulationState = ALTITUDE_ASL_ESTIMATED;
    osdRefresh();
    displayPortTestBufferSubstring(14, 7, "%c10.0%cE", SYM_ALTITUDE, SYM_M);
#else
    displayPortTestBufferSubstring(24, 7, "%c9.5%c", SYM_ALTITUDE, SYM_M);
#endif

    stateFlags = previousState;
    aslSimulationState = previousAslState;
    if (!hadGps) {
        sensorsClear(SENSOR_GPS);
    }
}
/*
 * Tests the blackbox statistic with a device that does not give its size (the virtual blackbox of SITL).
 */
TEST_F(OsdTest, TestStatsBlackboxDeviceWithoutSize)
{
    // given
    // no visible elements
    for (int i = 0; i < OSD_ITEM_COUNT; i++) {
        osdElementConfigMutable()->item_pos[i] = 0;
    }
    osdAnalyzeActiveElements();

    // and
    // only the blackbox statistic
    const uint32_t enabledStats = osdConfig()->enabled_stats;
    osdConfigMutable()->enabled_stats = 0;
    osdStatSetState(OSD_STAT_BLACKBOX, true);

    // and
    blackboxConfigMutable()->device = BLACKBOX_DEVICE_VIRTUAL;

    // when
    doTestArm();
    simulateFlight();
    doTestDisarm();

    // then
    const std::string screen(testDisplayPortBuffer, UNITTEST_DISPLAYPORT_BUFFER_LEN);
    const size_t label = screen.find("BLACKBOX");
    ASSERT_NE(std::string::npos, label);
    EXPECT_EQ(std::string("BLACKBOX") + std::string(10, ' ') + ": OK", screen.substr(label, 22));

    osdConfigMutable()->enabled_stats = enabledStats;
    blackboxConfigMutable()->device = BLACKBOX_DEVICE_NONE;
}

// STUBS
extern "C" {
    bool featureIsEnabled(uint32_t f) { return simulationFeatureFlags & f; }

    const char *osdCustomTextGet(void) { return "123456789012345678901234567890X"; }

    int mspSerialPush(serialPortIdentifier_e, uint8_t cmd, uint8_t *data, int length, mspDirection_e, mspVersion_e)
    {
        if (cmd == MSP_DISPLAYPORT && data[0] == MSP_DP_WRITE_STRING) {
            const int column = data[2];
            const int textLength = length - 4;
            if (mspTextLength == 0) {
                mspTextColumn = column;
            }
            for (int i = 0; i < textLength && column + i < OSD_HD_COLS; i++) {
                mspTextBuffer[column + i] = data[4 + i];
            }
            mspTextLength += textLength;
        }
        return length;
    }

    uint32_t mspSerialTxBytesFree(serialPortIdentifier_e) { return UINT32_MAX; }
    mspDescriptor_t getMspSerialPortDescriptor(const serialPortIdentifier_e) { return 0; }
    uint8_t debugMode;

    void beeperConfirmationBeeps(uint8_t) {}

    bool isModeActivationConditionPresent(boxId_e) {
        return false;
    }

    bool IS_RC_MODE_ACTIVE(boxId_e) {
        return false;
    }

    uint32_t micros() {
        return simulationTime;
    }

    uint32_t millis() {
        return micros() / 1000;
    }

    bool isBeeperOn() {
        return false;
    }

    bool isAirmodeEnabled() {
        return false;
    }

    uint8_t getCurrentPidProfileIndex() {
        return 0;
    }

    uint8_t getCurrentControlRateProfileIndex() {
        return 0;
    }

    uint8_t getCurrentBatteryProfileIndex() {
        return 0;
    }

    batteryState_e getBatteryState() {
        return simulationBatteryState;
    }

    uint8_t getBatteryCellCount() {
        return simulationBatteryCellCount;
    }

    uint16_t getBatteryVoltage() {
        return simulationBatteryVoltage;
    }

    uint16_t getBatteryAverageCellVoltage() {
        return simulationBatteryVoltage / simulationBatteryCellCount;
    }

    uint8_t calculateBatteryPercentageRemaining(void) {
        return simulationBatteryPercentage;
    }

    int32_t getAmperage() {
        return simulationBatteryAmperage;
    }

    int32_t getMAhDrawn() {
        return simulationMahDrawn;
    }

    float getWhDrawn() {
        return simulationWhDrawn;
    }

    int32_t getEstimatedAltitudeCm() {
        return simulationAltitude;
    }

    aslAltitudeState_e getAltitudeAsl(int32_t *aslAlt) {
        *aslAlt = simulationAltitude;
        return aslSimulationState;
    }

    int16_t getEstimatedVario() {
        return simulationVerticalSpeed;
    }

    int32_t blackboxGetLogNumber() {
        return 0;
    }

    bool isBlackboxDeviceWorking() {
        return true;
    }

    bool isBlackboxDeviceFull() {
        return false;
    }

    bool isSerialTransmitBufferEmpty(const serialPort_t *) {
        return false;
    }

    void serialWrite(serialPort_t *, uint8_t) {}

    bool cmsDisplayPortRegister(displayPort_t *) {
        return false;
    }

    uint16_t getRssi(void) { return rssi; }

#ifdef USE_RX_RSSI_DBM
    int16_t getRssiDbm(void) { return simulationRssiDbm; }
    int8_t getActiveAntenna(void) { return 0; }
#endif

    uint8_t getRssiPercent(void) { return scaleRange(rssi, 0, RSSI_MAX_VALUE, 0, 100); }

    uint16_t rxGetLinkQuality(void) { return LINK_QUALITY_MAX_VALUE; }

    uint16_t getCoreTemperatureCelsius(void) { return simulationCoreTemperature; }

    bool isCrashFlipModeActive(void) { return false; }

    float pidItermAccelerator(void) { return 1.0; }
    uint8_t getMotorCount(void){ return simulationMotorCount; }
    bool areMotorsRunning(void){ return true; }
    bool pidOsdAntiGravityActive(void) { return false; }
    bool failsafeIsActive(void) { return false; }
    bool gpsRescueIsConfigured(void) { return false; }
    bool gpsIsHealthy(void) { return simulationGpsHealthy; }
    int8_t calculateThrottlePercent(void) { return 0; }
#ifdef USE_DSHOT_TELEMETRY
    float getDshotRpm(uint8_t motorIndex)
    {
        simulationDshotRpmReads++;
        return simulationDshotRpm[motorIndex];
    }
    float getDshotRpmAverage(void) { return 0; }
#endif

    uint32_t persistentObjectRead(persistentObjectId_e) { return 0; }
    void persistentObjectWrite(persistentObjectId_e, uint32_t) {}
    bool isUpright(void) { return true; }
    float getMotorOutputLow(void) { return 1000.0; }
    float getMotorOutputHigh(void) { return 2047.0; }
    void schedulerIgnoreTaskStateTime(void) { }
    void schedulerIgnoreTaskExecRate(void) { }
    void schedulerIgnoreTaskExecTime(void) { }
    bool schedulerGetIgnoreTaskExecTime() { return false; }
    void schedulerSetNextStateTime(timeDelta_t) {}
}
