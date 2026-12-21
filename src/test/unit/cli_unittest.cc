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

#include <limits.h>

#include <math.h>

extern "C" {
    #include "platform.h"
    #include "target.h"
    #include "build/version.h"
    #include "io/gps.h"
    #include "cli/cli.h"
    #include "cli/settings.h"
    #include "cli/settings_value.h"
    #include "common/printf.h"
    #include "common/maths.h"
    #include "common/gps_conversion.h"
    #include "config/feature.h"
    #include "drivers/buf_writer.h"
    #include "drivers/vtx_common.h"
    #include "config/config.h"
    #include "fc/rc_adjustments.h"
    #include "fc/runtime_config.h"
    #include "flight/flight_plan_nav.h"
    #include "flight/mixer.h"
    #include "flight/pid.h"
    #include "flight/servos.h"
    #include "io/beeper.h"
    #include "io/ledstrip.h"
    #include "io/serial.h"
    #include "io/serial_feature_map.h"
    #include "io/vtx.h"
    #include "msp/msp.h"
    #include "msp/msp_box.h"
    #include "osd/osd.h"
    #include "pg/pg.h"
    #include "pg/flight_plan.h"
    #include "pg/gps_rescue.h"
    #include "pg/pg_ids.h"
    #include "pg/beeper.h"
    #include "pg/gps.h"
    #include "pg/pilot.h"
    #include "pg/rx.h"
    #include "rx/rx.h"
    #include "scheduler/scheduler.h"
    #include "sensors/acceleration.h"
    #include "sensors/battery.h"
    #include "sensors/gyro.h"

    void cliSet(const char *cmdName, char *cmdline);
    void cliHelp(const char *cmdName, char *cmdline);
    int cliGetSettingIndex(char *name, uint8_t length);
    void *cliGetValuePointer(const clivalue_t *value);

    typedef struct unitTest32_s {
        uint32_t u32;
        int32_t i32;
    } unitTest32_t;

    const clivalue_t valueTable[] = {
        { .name = "array_unit_test",   .type = VAR_INT8  | MODE_ARRAY  | MASTER_VALUE, .config = { .array = { .length = 3}},                     .pgn = PG_RESERVED_FOR_TESTING_1, .offset = 0 },
        { .name = "str_unit_test",     .type = VAR_UINT8 | MODE_STRING | MASTER_VALUE, .config = { .string = { 0, 16, 0 }},                      .pgn = PG_RESERVED_FOR_TESTING_1, .offset = 0 },
        { .name = "wos_unit_test",     .type = VAR_UINT8 | MODE_STRING | MASTER_VALUE, .config = { .string = { 0, 16, STRING_FLAGS_WRITEONCE }}, .pgn = PG_RESERVED_FOR_TESTING_1, .offset = 0 },
        { .name = "u32_unit_test",     .type = VAR_UINT32 | MODE_DIRECT | MASTER_VALUE, .config = { .u32Max = UINT32_MAX },                     .pgn = PG_RESERVED_FOR_TESTING_2, .offset = offsetof(unitTest32_t, u32) },
        { .name = "i32_unit_test",     .type = VAR_INT32  | MODE_DIRECT | MASTER_VALUE, .config = { .d32Max = 1000000 },                        .pgn = PG_RESERVED_FOR_TESTING_2, .offset = offsetof(unitTest32_t, i32) },
#if ENABLE_OSD_ELEMENT_ALIGNMENT
        { .name = "osd_alignments", .type = VAR_UINT32 | MODE_ARRAY | MASTER_VALUE,
          .config = { .array = { OSD_ALIGNMENT_WORDS } }, .pgn = PG_OSD_CONFIG,
          .offset = offsetof(osdConfig_t, item_alignment) },
#define OSD_POSITION_SETTING(key, item) \
        { .name = key, .type = VAR_UINT16 | MASTER_VALUE, .config = { .minmaxUnsigned = { 0, OSD_POSCFG_MAX } }, \
          .pgn = PG_OSD_ELEMENT_CONFIG, .offset = offsetof(osdElementConfig_t, item_pos[item]) }
        OSD_POSITION_SETTING("osd_altitude_pos", OSD_ALTITUDE),
        OSD_POSITION_SETTING("osd_home_dist_pos", OSD_HOME_DIST),
        OSD_POSITION_SETTING("osd_camera_frame_pos", OSD_CAMERA_FRAME),
        OSD_POSITION_SETTING("osd_sys_bitrate_pos", OSD_SYS_BITRATE),
#ifdef USE_PITOT
        OSD_POSITION_SETTING("osd_airspeed", OSD_AIRSPEED),
#endif
#undef OSD_POSITION_SETTING
#endif
    };
    const uint16_t valueTableEntryCount = ARRAYLEN(valueTable);
    // settingNameHash("absent_unit_test"), as src/utils/gen-settings-absent.py writes it
    const uint16_t absentSettingHashes[] = { 0x59c2, 0 };
    const lookupTableEntry_t lookupTables[] = {};
    static const char *stubIdentifierName(int) { return "NONE"; }
    static bool stubIdentifierValue(const char *, int *value) { *value = SERIAL_PORT_NONE; return true; }
    static const char *stubIdentifierNameAt(unsigned index) { return index == 0 ? "NONE" : NULL; }
    const identifierLookupEntry_t identifierLookups[IDENTIFIER_LOOKUP_COUNT] = {
        [IDENTIFIER_LOOKUP_SERIAL_PORT] = { stubIdentifierName, stubIdentifierValue, stubIdentifierNameAt },
    };
    const char * const lookupTableOsdDisplayPortDevice[] = {};
    const char * const buildKey = NULL;
    const char * const releaseName = NULL;

    gyro_t gyro;

    PG_REGISTER(osdConfig_t, osdConfig, PG_OSD_CONFIG, 0);
    PG_REGISTER(osdElementConfig_t, osdElementConfig, PG_OSD_ELEMENT_CONFIG, 0);
    PG_REGISTER(batteryConfig_t, batteryConfig, PG_BATTERY_CONFIG, 0);
    PG_REGISTER(ledStripConfig_t, ledStripConfig, PG_LED_STRIP_CONFIG, 0);
    PG_REGISTER(ledStripStatusModeConfig_t, ledStripStatusModeConfig, PG_LED_STRIP_STATUS_MODE_CONFIG, 0);
    PG_REGISTER(systemConfig_t, systemConfig, PG_SYSTEM_CONFIG, 0);
    PG_REGISTER(pilotConfig_t, pilotConfig, PG_PILOT_CONFIG, 0);
    PG_REGISTER_ARRAY(adjustmentRange_t, MAX_ADJUSTMENT_RANGE_COUNT, adjustmentRanges, PG_ADJUSTMENT_RANGE_CONFIG, 0);
    PG_REGISTER_ARRAY(modeActivationCondition_t, MAX_MODE_ACTIVATION_CONDITION_COUNT, modeActivationConditions, PG_MODE_ACTIVATION_PROFILE, 0);
    PG_REGISTER(mixerConfig_t, mixerConfig, PG_MIXER_CONFIG, 0);
    PG_REGISTER_ARRAY(motorMixer_t, MAX_SUPPORTED_MOTORS, customMotorMixer, PG_MOTOR_MIXER, 0);
    PG_REGISTER_ARRAY(servoParam_t, MAX_SUPPORTED_SERVOS, servoParams, PG_SERVO_PARAMS, 0);
    PG_REGISTER_ARRAY(servoMixer_t, MAX_SERVO_RULES, customServoMixers, PG_SERVO_MIXER, 0);
    PG_REGISTER(beeperConfig_t, beeperConfig, PG_BEEPER_CONFIG, 0);
    PG_REGISTER(rxConfig_t, rxConfig, PG_RX_CONFIG, 0);
    PG_REGISTER(serialConfig_t, serialConfig, PG_SERIAL_CONFIG, 0);
    PG_REGISTER_ARRAY(rxChannelRangeConfig_t, NON_AUX_CHANNEL_COUNT, rxChannelRangeConfigs, PG_RX_CHANNEL_RANGE_CONFIG, 0);
    PG_REGISTER_ARRAY(rxFailsafeChannelConfig_t, MAX_SUPPORTED_RC_CHANNEL_COUNT, rxFailsafeChannelConfigs, PG_RX_FAILSAFE_CHANNEL_CONFIG, 0);
    PG_REGISTER(pidConfig_t, pidConfig, PG_PID_CONFIG, 0);
    PG_REGISTER(gyroConfig_t, gyroConfig, PG_GYRO_CONFIG, 0);
    PG_REGISTER(gpsConfig_t, gpsConfig, PG_GPS_CONFIG, 0);
    PG_REGISTER(gpsRescueConfig_t, gpsRescueConfig, PG_GPS_RESCUE, 0);

    PG_REGISTER_WITH_RESET_FN(int8_t, unitTestData, PG_RESERVED_FOR_TESTING_1, 0);
    PG_REGISTER(unitTest32_t, unitTest32Data, PG_RESERVED_FOR_TESTING_2, 0);
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

const bool PRINT_TEST_DATA = false;

// Verifies that cliSet correctly parses and stores an array-type setting
// with mixed positive and negative integer values.
TEST(CLIUnittest, TestCliSetArray)
{
    char *str = (char *)"array_unit_test    =   123,  -3  , 1";
    cliSet("", str);

    const uint16_t index = cliGetSettingIndex(str, 15);
    EXPECT_LT(index, valueTableEntryCount);

    const clivalue_t val = valueTable[index];
    int8_t *data = (int8_t *)cliGetValuePointer(&val);

    if (PRINT_TEST_DATA) {
        printf("\n===============================\n");
        for(int i = 0; i < val.config.array.length; i++){
            printf("data[%d] = %d\n", i, data[i]);
        }
        printf("\n===============================\n");
    }

    EXPECT_EQ(123, data[0]);
    EXPECT_EQ( -3, data[1]);
    EXPECT_EQ(  1, data[2]);
}

// Verifies that cliSet correctly writes a string value into a string-type setting
// without any special flags (e.g. write-once protection).
TEST(CLIUnittest, TestCliSetStringNoFlags)
{
    char *str = (char *)"str_unit_test    =   SAMPLE";
    cliSet("", str);

    const uint16_t index = cliGetSettingIndex(str, 13);
    EXPECT_LT(index, valueTableEntryCount);

    const clivalue_t val = valueTable[index];
    uint8_t *data = (uint8_t *)cliGetValuePointer(&val);

    if (PRINT_TEST_DATA) {
        printf("\n===============================\n");
        for(int i = 0; i < val.config.string.maxlength && data[i] != 0; i++){
            printf("data[%d] = %d (%c)\n", i, data[i], data[i]);
        }
        printf("\n===============================\n");
    }

    EXPECT_EQ('S', data[0]);
    EXPECT_EQ('A', data[1]);
    EXPECT_EQ('M', data[2]);
    EXPECT_EQ('P', data[3]);
    EXPECT_EQ('L', data[4]);
    EXPECT_EQ('E', data[5]);
    EXPECT_EQ(0,   data[6]);
}

// Verifies that a write-once string setting ignores subsequent writes after
// the initial value is set, preserving the original value on re-assignment.
TEST(CLIUnittest, TestCliSetStringWriteOnce)
{
    char *str1 = (char *)"wos_unit_test    =   SAMPLE";
    char *str2 = (char *)"wos_unit_test    =   ELPMAS";
    cliSet("", str1);

    const uint16_t index = cliGetSettingIndex(str1, 13);
    EXPECT_LT(index, valueTableEntryCount);

    const clivalue_t val = valueTable[index];

    uint8_t *data = (uint8_t *)cliGetValuePointer(&val);
    if (PRINT_TEST_DATA) {
        printf("\n===============================\n");
        for(int i = 0; i < val.config.string.maxlength && data[i] != 0; i++){
            printf("data[%d] = %d (%c)\n", i, data[i], data[i]);
        }
        printf("\n===============================\n");
    }
    EXPECT_EQ('S', data[0]);
    EXPECT_EQ('A', data[1]);
    EXPECT_EQ('M', data[2]);
    EXPECT_EQ('P', data[3]);
    EXPECT_EQ('L', data[4]);
    EXPECT_EQ('E', data[5]);
    EXPECT_EQ(0,   data[6]);

    cliSet("", str2);

    EXPECT_EQ('S', data[0]);
    EXPECT_EQ('A', data[1]);
    EXPECT_EQ('M', data[2]);
    EXPECT_EQ('P', data[3]);
    EXPECT_EQ('L', data[4]);
    EXPECT_EQ('E', data[5]);
    EXPECT_EQ(0,   data[6]);

    cliSet("", str1);

    EXPECT_EQ('S', data[0]);
    EXPECT_EQ('A', data[1]);
    EXPECT_EQ('M', data[2]);
    EXPECT_EQ('P', data[3]);
    EXPECT_EQ('L', data[4]);
    EXPECT_EQ('E', data[5]);
    EXPECT_EQ(0,   data[6]);
}

// STUBS
extern "C" {

int16_t debug[8];
float motor_disarmed[MAX_SUPPORTED_MOTORS];

uint16_t batteryWarningVoltage;
uint8_t useHottAlarmSoundPeriod (void) { return 0; }
const uint32_t baudRates[] = {0, 9600, 19200, 38400, 57600, 115200, 230400, 250000, 400000}; // see baudRate_e

uint8_t debugMode;
int32_t schedLoopStartCycles;
int32_t taskGuardCycles;

uint32_t micros(void) {return 0;}

// flight plan executor, as far as the 'waypoint' command reaches it
static bool navFlyingMission;
static int navMissionChangedCalls;
bool flightPlanNavIsFlyingMission(void) { return navFlyingMission; }
static bool groundStartPending;
bool mavlinkMissionStartPending(void) { return groundStartPending; }
void flightPlanNavMissionChanged(void) { navMissionChangedCalls++; }
bool flightPlanNavIsActive(void) { return false; }
flightPlanNavState_e flightPlanNavGetState(void) { return FP_NAV_IDLE; }
uint8_t flightPlanNavGetCurrentIndex(void) { return 0; }
flightPlanAbortReason_e flightPlanNavGetAbortReason(void) { return FP_ABORT_NONE; }
float flightPlanNavGetDistanceToWaypointM(void) { return -1.0f; }
int32_t flightPlanNavGetBearingToWaypointDeciDeg(void) { return -1; }
uint16_t flightPlanNavGetEtaSeconds(void) { return 0; }

// serial_feature_map is referenced by printSerial(); the CLI unit tests do not
// exercise it, so stubs are sufficient.
uint8_t serialDefaultPortBaud(serialBaudClass_e baudClass)
{
    (void)baudClass;
    return BAUD_115200;
}

uint8_t serialSynthesizePortBaud(serialPortIdentifier_e identifier, serialBaudClass_e baudClass)
{
    (void)identifier;
    (void)baudClass;
    return BAUD_115200;
}

uint32_t serialSynthesizeFunctionMask(serialPortIdentifier_e identifier)
{
    (void)identifier;
    return 0;
}

unsigned serialGetPortClaims(serialPortIdentifier_e identifier, serialPortClaim_t *claims, unsigned maxClaims)
{
    (void)identifier;
    (void)claims;
    (void)maxClaims;
    return 0;
}

uint32_t serialFunctionMaskFromLegacy(uint32_t legacyMask)
{
    return legacyMask;
}

bool serialApplyFunctionMask(serialPortIdentifier_e identifier, uint32_t mask)
{
    (void)identifier;
    (void)mask;
    return true;
}

void serialApplyPortBaud(serialPortIdentifier_e identifier, serialBaudClass_e baudClass, uint8_t baudIndex)
{
    (void)identifier;
    (void)baudClass;
    (void)baudIndex;
}

const serialPortIdentifier_e serialPortIdentifiers[SERIAL_PORT_COUNT] = {
    SERIAL_PORT_USB_VCP,
    SERIAL_PORT_USART1,
    SERIAL_PORT_USART2,
    SERIAL_PORT_USART3,
    SERIAL_PORT_UART4,
    SERIAL_PORT_UART5,
    SERIAL_PORT_SOFTSERIAL1,
    SERIAL_PORT_SOFTSERIAL2,
};

int32_t getAmperage(void)
{
    return 100;
}

uint16_t getBatteryVoltage(void)
{
    return 42;
}

batteryState_e getBatteryState(void)
{
    return BATTERY_OK;
}

uint8_t calculateBatteryPercentageRemaining(void)
{
    return 67;
}

uint8_t getMotorCount()
{
    return 4;
}

size_t getEEPROMStorageSize()
{
    return 0;
}


void setPrintfSerialPort(struct serialPort_s) {}

static const box_t boxes[] = { { "DUMMYBOX", 0, 0 } };
const box_t *findBoxByPermanentId(uint8_t) { return &boxes[0]; }
const box_t *findBoxByBoxId(boxId_e) { return &boxes[0]; }

int8_t unitTestDataArray[3];

void pgResetFn_unitTestData(int8_t *)
{}

uint32_t getBeeperOffMask(void) { return 0; }
uint32_t getPreferredBeeperOffMask(void) { return 0; }

void beeper(beeperMode_e) {}
void beeperSilence(void) {}
void beeperConfirmationBeeps(uint8_t) {}
void beeperWarningBeeps(uint8_t) {}
void beeperUpdate(timeUs_t) {}
uint32_t getArmingBeepTimeMicros(void) {return 0;}
beeperMode_e beeperModeForTableIndex(int) {return BEEPER_SILENCE;}
uint32_t beeperModeMaskForTableIndex(int idx) {UNUSED(idx); return 0;}
const char *beeperNameForTableIndex(int) {return NULL;}
int beeperTableEntryCount(void) {return 0;}
bool isBeeperOn(void) {return false;}
void beeperOffSetAll(uint8_t) {}
void setBeeperOffMask(uint32_t) {}
void setPreferredBeeperOffMask(uint32_t) {}

void beeperOffSet(uint32_t) {}
void beeperOffClear(uint32_t) {}
void beeperOffClearAll(void) {}
bool parseColor(int, const char *) {return false; }
bool resetEEPROM(configResetReason_e, uint16_t) { return true; }
void bufWriterFlush(bufWriter_t *) {}
void mixerResetDisarmedMotors(void) {}

typedef enum {
    DUMMY
} pageId_e;

void dashboardShowFixedPage(pageId_e){}
void dashboardUpdate(timeUs_t) {}

bool parseLedStripConfig(int, const char *){return false; }
const char rcChannelLetters[] = "AERT12345678abcdefgh";

void parseRcChannels(const char *, rxConfig_t *){}
void mixerLoadMix(int, motorMixer_t *) {}
bool setModeColor(ledModeIndex_e, int, int) { return false; }
float motorConvertFromExternal(uint16_t) { return 1.0; }
void motorShutdown(void) { }
uint8_t getCurrentPidProfileIndex(void){ return 1; }
uint8_t getCurrentControlRateProfileIndex(void){ return 1; }
void changeControlRateProfile(uint8_t) {}
void resetAllRxChannelRangeConfigurations(rxChannelRangeConfig_t *) {}
void writeEEPROM() {}
baudRate_e lookupBaudRateIndex(uint32_t){return BAUD_9600; }
serialPortUsage_t *findSerialPortUsageByIdentifier(serialPortIdentifier_e){ return NULL; }
serialPort_t *openSerialPort(serialPortIdentifier_e, serialPortFunction_e, serialReceiveCallbackPtr, void *, uint32_t, portMode_e, portOptions_e) { return NULL; }
void serialPassthrough(serialPort_t *, serialPort_t *, serialConsumer *, serialConsumer *) {}
uint32_t millis(void) { return 0; }
uint8_t getBatteryCellCount(void) { return 1; }
void servoMixerLoadMix(int) {}
const char * getBatteryStateString(void){ return "_getBatteryStateString_"; }
uint32_t getCycleCounter(void) { return 0; }
uint32_t clockMicrosToCycles(uint32_t micros) { return micros; }

uint32_t stackTotalSize(void) { return 0x4000; }
uint32_t stackHighMem(void) { return 0x80000000; }
uint16_t getEEPROMConfigSize(void) { return 1024; }

uint8_t __config_start = 0x00;
uint8_t __config_end = 0x10;
uint16_t averageSystemLoadPercent = 0;

timeDelta_t getTaskDeltaTimeUs(taskId_e){ return 0; }
uint16_t currentRxIntervalUs = 9000;

/*const char *armingDisableFlagNames[]= {
"DUMMYDISABLEFLAGNAME"
};*/

void getTaskInfo(taskId_e, taskInfo_t *) {}
void getCheckFuncInfo(cfCheckFuncInfo_t *) {}
void schedulerResetTaskMaxExecutionTime(taskId_e) {}
void schedulerResetCheckFunctionMaxExecutionTime(void) {}
void schedulerIgnoreTaskExecTime(void) {}

const char * const targetName = "UNITTEST";
const char * const buildDate = "Jan 01 2017";
const char * const buildTime = "00:00:00";
const char * const shortGitRevision = "MASTER";

//uint32_t serialRxBytesWaiting(const serialPort_t *) {return 0;}
//uint8_t serialRead(serialPort_t *){return 0;}

// A full dump includes the mixer, LEDs and all receiver channels before the master settings.
static char cliOutput[8192];
static unsigned cliOutputLen = 0;

static void cliOutputReset(void)
{
    cliOutputLen = 0;
    cliOutput[0] = '\0';
}

void bufWriterAppend(bufWriter_t *, uint8_t ch)
{
    printf("%c", ch);
    if (cliOutputLen < sizeof(cliOutput) - 1) {
        cliOutput[cliOutputLen++] = ch;
        cliOutput[cliOutputLen] = '\0';
    }
}
//void serialWriteBufShim(void *, const uint8_t *, int) {}
void bufWriterInit(bufWriter_t *, uint8_t *, int, bufWrite_t, void *) { }
//void setArmingDisabled(armingDisableFlags_e) {}

void waitForSerialPortToFinishTransmitting(serialPort_t *) {}
void systemResetToBootloader(void) {}
void resetConfig(void) {}
void systemReset(void) {}
void writeUnmodifiedConfigToEEPROM(void) {}

void changePidProfile(uint8_t) {}
void changeBatteryProfile(uint8_t) {}
uint8_t getCurrentBatteryProfileIndex(void) { return 0; }
bool serialIsPortAvailable(serialPortIdentifier_e) { return false; }
int findSerialPortIndexByIdentifier(serialPortIdentifier_e) { return -1; }
void generateLedConfig(ledConfig_t *, char *, size_t) {}
//bool isSerialTransmitBufferEmpty(const serialPort_t *) {return true; }
//void serialWrite(serialPort_t *, uint8_t ch) { printf("%c", ch);}

//void serialSetCtrlLineStateCb(serialPort_t *, void (*)(void *, uint16_t ), void *) {}
void serialSetCtrlLineStateDtrPin(serialPort_t *, ioTag_t ) {}
void serialSetCtrlLineState(serialPort_t *, uint16_t ) {}

serialPortIdentifier_e findSerialPortByName(const char* portName, int (*cmp)(const char *portName, const char *candidate))
{
    UNUSED(portName);
    UNUSED(cmp);
    return SERIAL_PORT_NONE;
}

const char* serialName(serialPortIdentifier_e identifier, const char* notFound)
{
    UNUSED(identifier);
    return notFound;
}

//void serialSetBaudRateCb(serialPort_t *, void (*)(serialPort_t *context, uint32_t baud), serialPort_t *) {}
void rescheduleTask(taskId_e, timeDelta_t){}
void schedulerSetNextStateTime(timeDelta_t ){}
char *getBoardName(void) { return NULL; }
char *getManufacturerId(void) { return NULL; }
bool boardInformationIsSet(void) { return true; }

bool setBoardName(char *newBoardName) { UNUSED(newBoardName); return true; };
bool setManufacturerId(char *newManufacturerId) { UNUSED(newManufacturerId); return true; };
bool persistBoardInformation(void) { return true; };

const char * const *sensorHardwareNames(sensorIndex_e, int *count) { if (count) *count = 0; return NULL; }
sensorIndex_e sensorIndexFromName(const char *) { return SENSOR_INDEX_COUNT; }
const char *sensorTypeName(sensorIndex_e) { return NULL; }

void activeAdjustmentRangeReset(void) {}
void analyzeModeActivationConditions(void) {}
bool isModeActivationConditionConfigured(const modeActivationCondition_t *, const modeActivationCondition_t *) { return false; }

void delay(uint32_t) {}
displayPort_t *osdGetDisplayPort(osdDisplayPortDevice_e *) { return NULL; }
const char *getMcuTypeName(void) { return targetName; }
float getCurrentRxRateHz(void) { return 0; }
uint16_t getAverageSystemLoadPercent(void) { return 0; }
bool getRxRateValid(void) { return false; }
const uint16_t *getBuildOptions(unsigned *count) { *count = 0; return NULL; }
}

// Verifies cliGetSettingByName returns "name = value" for an array setting.
TEST(CLIUnittest, TestGetSettingByNameArray)
{
    // First set the array to known values
    char *str = (char *)"array_unit_test = 10,-20,30";
    cliSet("", str);

    char buf[128];
    memset(buf, 0, sizeof(buf));
    int written = cliGetSettingByName("array_unit_test", buf, sizeof(buf));

    EXPECT_GT(written, 0);
    ASSERT_LT((size_t)written, sizeof(buf));
    buf[written] = '\0';
    EXPECT_STREQ("array_unit_test = 10,-20,30", buf);
}

// Verifies cliGetSettingByName returns "name = value" for a string setting.
TEST(CLIUnittest, TestGetSettingByNameString)
{
    char *str = (char *)"str_unit_test = HELLO";
    cliSet("", str);

    char buf[128];
    memset(buf, 0, sizeof(buf));
    int written = cliGetSettingByName("str_unit_test", buf, sizeof(buf));

    EXPECT_GT(written, 0);
    ASSERT_LT((size_t)written, sizeof(buf));
    buf[written] = '\0';
    EXPECT_STREQ("str_unit_test = HELLO", buf);
}

// Verifies cliGetSettingByName returns -1 for a nonexistent setting.
TEST(CLIUnittest, TestGetSettingByNameNotFound)
{
    char buf[128];
    int written = cliGetSettingByName("nonexistent_setting", buf, sizeof(buf));
    EXPECT_EQ(-1, written);
}

// Verifies cliGetSettingByName truncates output when buffer is small.
TEST(CLIUnittest, TestGetSettingByNameSmallBuffer)
{
    char *str = (char *)"array_unit_test = 1,2,3";
    cliSet("", str);

    char buf[10];
    memset(buf, 0, sizeof(buf));
    int written = cliGetSettingByName("array_unit_test", buf, sizeof(buf));

    EXPECT_LT(written, 0); // truncated output must return error
}

// The reply is "name = value", always longer than the name alone, so a buffer
// sized from the requested name -- all a read request carries -- can never hold
// it. MSP2_CLI_SETTING sized its scratch buffer exactly that way, so every read
// over MSP answered MSP_RESULT_ERROR while writes appeared to work (there the
// request carries the value too, so it happens to fit). Pins the caller contract.
TEST(CLIUnittest, TestGetSettingByNameRejectsBufferSizedToNameOnly)
{
    const char *name = "array_unit_test";
    char buf[128];
    memset(buf, 0, sizeof(buf));

    EXPECT_EQ(-1, cliGetSettingByName(name, buf, strlen(name) + 1));
}

// Verifies cliGetSettingByName returns 0 when buffer length is zero.
TEST(CLIUnittest, TestGetSettingByNameZeroBuffer)
{
    char buf[1];
    int written = cliGetSettingByName("array_unit_test", buf, 0);
    EXPECT_EQ(0, written);
}

#ifdef USE_MSP_CLI_COMMAND
#if ENABLE_OSD_ELEMENT_ALIGNMENT
TEST(CLIUnittest, OsdAlignmentUsesPositionNamesAndPreservesOtherItems)
{
    char buf[128];
    ASSERT_TRUE(cliSetSettingByName("osd_alignments = 1,0,0,0,0,0,0,0"));
    cliExecuteCommand("osd_align osd_altitude_pos right", buf, sizeof(buf));
    ASSERT_GT(cliGetSettingByName("osd_alignments", buf, sizeof(buf)), 0);
    EXPECT_STREQ("osd_alignments = 2147483649,0,0,0,0,0,0,0", buf);
    cliExecuteCommand("osd_align osd_custom_msg4 CENTER", buf, sizeof(buf));
#ifdef USE_PITOT
    cliExecuteCommand("osd_align osd_airspeed RIGHT", buf, sizeof(buf));
    EXPECT_EQ(OSD_ALIGN_RIGHT, osdGetElementAlignment(osdConfig(), OSD_AIRSPEED));
#endif

    cliOutputReset();
    cliExecuteCommand("osd_align", buf, sizeof(buf));
    EXPECT_NE(nullptr, strstr(cliOutput, "osd_align osd_altitude_pos RIGHT"));
    EXPECT_NE(nullptr, strstr(cliOutput, "osd_align osd_home_dist_pos LEFT"));

    cliOutputReset();
    cliExecuteCommand("diff bare", buf, sizeof(buf));
    EXPECT_NE(nullptr, strstr(cliOutput, "osd_align osd_altitude_pos RIGHT"));
    EXPECT_NE(nullptr, strstr(cliOutput, "osd_align osd_custom_msg4 CENTER"));
#ifdef USE_PITOT
    EXPECT_NE(nullptr, strstr(cliOutput, "osd_align osd_airspeed RIGHT"));
#endif
    EXPECT_EQ(nullptr, strstr(cliOutput, "set osd_alignments"));
    EXPECT_EQ(nullptr, strstr(cliOutput, "osd_align osd_home_dist_pos"));

    cliOutputReset();
    cliExecuteCommand("dump bare", buf, sizeof(buf));
    ASSERT_LT(cliOutputLen, sizeof(cliOutput) - 1);
    EXPECT_NE(nullptr, strstr(cliOutput, "osd_align osd_altitude_pos RIGHT"));
    EXPECT_NE(nullptr, strstr(cliOutput, "osd_align osd_home_dist_pos LEFT"));
    EXPECT_EQ(nullptr, strstr(cliOutput, "osd_align osd_camera_frame_pos"));
    EXPECT_EQ(nullptr, strstr(cliOutput, "osd_align osd_sys_bitrate_pos"));
    EXPECT_EQ(nullptr, strstr(cliOutput, "set osd_alignments"));

    cliExecuteCommand("osd_align osd_altitude_pos LEFT", buf, sizeof(buf));
    EXPECT_EQ(OSD_ALIGN_LEFT, osdGetElementAlignment(osdConfig(), OSD_ALTITUDE));
    EXPECT_EQ(OSD_ALIGN_CENTER, osdGetElementAlignment(osdConfig(), OSD_CUSTOM_MSG3));
    pgReset(pgFind(PG_OSD_CONFIG));
}

TEST(CLIUnittest, OsdAlignmentRejectsInvalidOrUnsupportedElements)
{
    char buf[128];
    pgReset(pgFind(PG_OSD_CONFIG));
    for (const char *command : {
        "osd_align osd_altitude_pos",
        "osd_align osd_altitude_pos RIGHT extra",
        "osd_align osd_altitude_pos BAD",
        "osd_align osd_altitude RIGHT",
        "osd_align osd_camera_frame_pos RIGHT",
        "osd_align osd_sys_bitrate_pos CENTER",
        "osd_align osd_alignments RIGHT",
    }) {
        cliOutputReset();
        cliExecuteCommand(command, buf, sizeof(buf));
        EXPECT_NE(nullptr, strstr(cliOutput, "ERROR")) << command;
    }
    ASSERT_GT(cliGetSettingByName("osd_alignments", buf, sizeof(buf)), 0);
    EXPECT_STREQ("osd_alignments = 0,0,0,0,0,0,0,0", buf);
}
#endif

// Reboot/mode-switch/passthrough commands must be refused: cliExecuteCommand runs them
// against a NULL-vTable port, so reaching waitForSerialPortToFinishTransmitting() would fault.
TEST(CLIUnittest, TestCliExecuteCommandRefusesDangerous)
{
    char buf[64];
    EXPECT_EQ(CLI_COMMAND_REFUSED, cliExecuteCommand("bl", buf, sizeof(buf)));
    EXPECT_EQ(CLI_COMMAND_REFUSED, cliExecuteCommand("msc", buf, sizeof(buf)));
    EXPECT_EQ(CLI_COMMAND_REFUSED, cliExecuteCommand("serialpassthrough 1", buf, sizeof(buf)));
    EXPECT_EQ(CLI_COMMAND_REFUSED, cliExecuteCommand("defaults", buf, sizeof(buf)));
    EXPECT_FALSE(cliMode);
}

// 'exit' is a no-op (never reboots), and bad arguments are rejected.
TEST(CLIUnittest, TestCliExecuteCommandGuards)
{
    char buf[64];
    EXPECT_EQ(0, cliExecuteCommand("exit", buf, sizeof(buf)));
    EXPECT_EQ(CLI_COMMAND_REFUSED, cliExecuteCommand(NULL, buf, sizeof(buf)));
    EXPECT_EQ(CLI_COMMAND_REFUSED, cliExecuteCommand("version", buf, 0));

    cliMode = true; // already in a CLI session -> must refuse to avoid clobbering state
    EXPECT_EQ(CLI_COMMAND_REFUSED, cliExecuteCommand("version", buf, sizeof(buf)));
    cliMode = false;
}

// An inline comment must not be read as the 'nosave' argument: processCharacter() strips the
// comment before dispatch, so 'defaults' would run in its saving form and reboot.
TEST(CLIUnittest, TestCliExecuteCommandRefusesDefaultsWithCommentedNosave)
{
    char buf[64];
    EXPECT_EQ(CLI_COMMAND_REFUSED, cliExecuteCommand("defaults # nosave", buf, sizeof(buf)));
    EXPECT_EQ(CLI_COMMAND_REFUSED, cliExecuteCommand("defaults #nosave", buf, sizeof(buf)));
    EXPECT_EQ(CLI_COMMAND_REFUSED, cliExecuteCommand("defaults // nosave", buf, sizeof(buf)));
    EXPECT_FALSE(cliMode);
}

// Persisting or wiping the config while armed must be refused: writeEEPROM() blocks the
// flight loop, and this path is reachable from a telemetry link in flight.
TEST(CLIUnittest, TestCliExecuteCommandRefusesWhenArmed)
{
    char buf[64];
    armingFlags |= ARMED;
    EXPECT_EQ(CLI_COMMAND_REFUSED, cliExecuteCommand("save", buf, sizeof(buf)));
    EXPECT_EQ(CLI_COMMAND_REFUSED, cliExecuteCommand("defaults nosave", buf, sizeof(buf)));
    armingFlags &= ~ARMED;
    EXPECT_FALSE(cliMode);
}

// The CLI and the MAVLink mission protocol share the stored mission: an edit through either
// restarts the mission, and neither may change it under the executor while it is flown.
TEST(CLIUnittest, TestCliWaypointEditsNotifyNavigation)
{
    char buf[64];
    memset(flightPlanConfigMutable(), 0, sizeof(flightPlanConfig_t));
    navFlyingMission = false;
    navMissionChangedCalls = 0;

    cliExecuteCommand("waypoint insert 0 1.0 2.0 1000 500 FLYOVER 0 NONE", buf, sizeof(buf));
    EXPECT_EQ(1, flightPlanConfig()->waypointCount);
    EXPECT_EQ(1, navMissionChangedCalls);

    cliExecuteCommand("waypoint insert 1 1.5 2.5 1000 0 FLYBY 0 NONE", buf, sizeof(buf));
    EXPECT_EQ(2, flightPlanConfig()->waypointCount);
    EXPECT_EQ(2, navMissionChangedCalls);

    cliExecuteCommand("waypoint update 1 1.5 2.5 1200 300 FLYBY 0 NONE", buf, sizeof(buf));
    EXPECT_EQ(1200, flightPlanConfig()->waypoints[1].altitude);
    EXPECT_EQ(3, navMissionChangedCalls);

    cliExecuteCommand("waypoint remove 0", buf, sizeof(buf));
    EXPECT_EQ(1, flightPlanConfig()->waypointCount);
    EXPECT_EQ(4, navMissionChangedCalls);

    // Reading the mission is not a change
    cliExecuteCommand("waypoint list", buf, sizeof(buf));
    EXPECT_EQ(4, navMissionChangedCalls);

    cliExecuteCommand("waypoint clear", buf, sizeof(buf));
    EXPECT_EQ(0, flightPlanConfig()->waypointCount);
    EXPECT_EQ(5, navMissionChangedCalls);

    // A rejected edit changes nothing
    cliExecuteCommand("waypoint remove 0", buf, sizeof(buf));
    EXPECT_EQ(5, navMissionChangedCalls);
    EXPECT_FALSE(cliMode);
}

TEST(CLIUnittest, TestCliWaypointRefusesEditsWhileTheMissionIsFlown)
{
    char buf[64];
    memset(flightPlanConfigMutable(), 0, sizeof(flightPlanConfig_t));
    cliExecuteCommand("waypoint insert 0 1.0 2.0 1000 500 FLYOVER 0 NONE", buf, sizeof(buf));
    cliExecuteCommand("waypoint insert 1 1.5 2.5 1000 0 FLYBY 0 NONE", buf, sizeof(buf));
    const flightPlanConfig_t before = *flightPlanConfig();

    navMissionChangedCalls = 0;

    static const char * const edits[] = {
        "waypoint clear",
        "waypoint remove 0",
        "waypoint insert 0 3.0 4.0 1000 0 FLYOVER 0 NONE",
        "waypoint update 0 3.0 4.0 1000 0 FLYOVER 0 NONE",
    };
    // Either on its own refuses: the mission flies, or its ground start waits for a position
    for (bool *reason : { &groundStartPending, &navFlyingMission }) {
        navFlyingMission = false;
        groundStartPending = false;
        *reason = true;
        for (const char *edit : edits) {
            cliOutputReset();
            cliExecuteCommand(edit, buf, sizeof(buf));
            EXPECT_NE(nullptr, strstr(cliOutput, "MISSION IS BEING FLOWN")) << edit;
        }
    }
    EXPECT_EQ(0, memcmp(&before, flightPlanConfig(), sizeof(before)));
    EXPECT_EQ(0, navMissionChangedCalls);

    // Reading it is still allowed
    cliOutputReset();
    cliExecuteCommand("waypoint list", buf, sizeof(buf));
    EXPECT_EQ(nullptr, strstr(cliOutput, "MISSION IS BEING FLOWN"));

    navFlyingMission = false;
    memset(flightPlanConfigMutable(), 0, sizeof(flightPlanConfig_t));
    EXPECT_FALSE(cliMode);
}

// atoi("-1") gives -1. A check of only the upper limit let 'aux -1' write before the start
// of the array. A negative index must give the index range error.
TEST(CLIUnittest, TestCliAuxRejectsNegativeIndex)
{
    static_assert(MAX_MODE_ACTIVATION_CONDITION_COUNT == 20, "update the aux index tests");
    char buf[64];

    // Without the other arguments, the command clears the entry with memset()
    cliOutputReset();
    cliExecuteCommand("aux -1", buf, sizeof(buf));
    EXPECT_NE(nullptr, strstr(cliOutput, "INDEX NOT BETWEEN"));

    cliOutputReset();
    cliExecuteCommand("aux -1 0 1 1700 2100 0 0", buf, sizeof(buf));
    EXPECT_NE(nullptr, strstr(cliOutput, "INDEX NOT BETWEEN"));

    cliOutputReset();
    cliExecuteCommand("aux 20 0 1 1700 2100 0 0", buf, sizeof(buf));
    EXPECT_NE(nullptr, strstr(cliOutput, "INDEX NOT BETWEEN"));

    // The last index is valid
    cliOutputReset();
    cliExecuteCommand("aux 19 0 1 1700 2100 0 0", buf, sizeof(buf));
    EXPECT_EQ(nullptr, strstr(cliOutput, "INDEX NOT BETWEEN"));
    EXPECT_EQ(1, modeActivationConditions(19)->auxChannelIndex);

    memset(modeActivationConditionsMutable(19), 0, sizeof(modeActivationCondition_t));
    EXPECT_FALSE(cliMode);
}

// Same problem as 'aux': 'adjrange -1' wrote before the start of the array.
TEST(CLIUnittest, TestCliAdjrangeRejectsNegativeIndex)
{
    static_assert(MAX_ADJUSTMENT_RANGE_COUNT == 30, "update the adjrange index tests");
    char buf[64];

    // Without the other arguments, the command clears the entry with memset()
    cliOutputReset();
    cliExecuteCommand("adjrange -1", buf, sizeof(buf));
    EXPECT_NE(nullptr, strstr(cliOutput, "INDEX NOT BETWEEN"));

    cliOutputReset();
    cliExecuteCommand("adjrange -1 0 1 1700 2100 1 2", buf, sizeof(buf));
    EXPECT_NE(nullptr, strstr(cliOutput, "INDEX NOT BETWEEN"));

    cliOutputReset();
    cliExecuteCommand("adjrange 30 0 1 1700 2100 1 2", buf, sizeof(buf));
    EXPECT_NE(nullptr, strstr(cliOutput, "INDEX NOT BETWEEN"));

    // The last index is valid
    cliOutputReset();
    cliExecuteCommand("adjrange 29 0 1 1700 2100 1 2", buf, sizeof(buf));
    EXPECT_EQ(nullptr, strstr(cliOutput, "INDEX NOT BETWEEN"));
    EXPECT_EQ(1, adjustmentRanges(29)->auxChannelIndex);
    EXPECT_EQ(2, adjustmentRanges(29)->auxSwitchChannelIndex);

    memset(adjustmentRangesMutable(29), 0, sizeof(adjustmentRange_t));
    EXPECT_FALSE(cliMode);
}

// mmix stored any value fastA2F produced, including infinity and 1e30, which
// would feed the mixer and made printing the mix undefined behaviour (ftoa
// converts value * 1000 to int32_t). Weights must be finite and within +/-10,
// and a rejected command must leave the motor's mix unchanged.
TEST(CLIUnittest, TestCliMmixRejectsOutOfRangeWeights)
{
    char buf[64];
    cliExecuteCommand("mmix 0 1.0 -1.0 1.0 -1.0", buf, sizeof(buf));
    EXPECT_FLOAT_EQ(1.0f, customMotorMixer(0)->throttle);

    const char *const bad[] = {
        "mmix 0 1e30 0 0 0",
        "mmix 0 0 -10.5 0 0",
        "mmix 0 0 0 0 55555555555555555555555555555555555555555555555555.0",
    };
    for (const char *cmd : bad) {
        cliOutputReset();
        cliExecuteCommand(cmd, buf, sizeof(buf));
        EXPECT_NE(nullptr, strstr(cliOutput, "WEIGHT NOT BETWEEN")) << cmd;
        EXPECT_FLOAT_EQ(1.0f, customMotorMixer(0)->throttle) << cmd;
        EXPECT_FLOAT_EQ(-1.0f, customMotorMixer(0)->roll) << cmd;
        EXPECT_FLOAT_EQ(-1.0f, customMotorMixer(0)->yaw) << cmd;
    }

    cliExecuteCommand("mmix 0 10 -10 0.5 0", buf, sizeof(buf));
    EXPECT_FLOAT_EQ(10.0f, customMotorMixer(0)->throttle);
    EXPECT_FLOAT_EQ(-10.0f, customMotorMixer(0)->roll);
}
// processCharacter() strips a comment by terminating the line in place, so the
// comment text stays in the buffer after the NUL. checkCommand() stepped one past
// that NUL for a command with no arguments and handed the comment to the command
// as its arguments: 'rxfail #0 h' set channel 0 to hold, 'defaults #nosave' read
// "nosave". A comment must never act as an argument.
TEST(CLIUnittest, TestCliCommentIsNotParsedAsArguments)
{
    char buf[64];
    rxFailsafeChannelConfigsMutable(0)->mode = RX_FAILSAFE_MODE_AUTO;

    cliExecuteCommand("rxfail #0 h", buf, sizeof(buf));
    EXPECT_EQ(RX_FAILSAFE_MODE_AUTO, rxFailsafeChannelConfigs(0)->mode);

    // The comment's text reached the mode parser, where strchr() matched the
    // terminator and indexed past the mode table.
    cliExecuteCommand("rxfail #0    ", buf, sizeof(buf));
    EXPECT_EQ(RX_FAILSAFE_MODE_AUTO, rxFailsafeChannelConfigs(0)->mode);
}
#endif

// Verifies cliSetSettingByName sets an array value and round-trips via get.
TEST(CLIUnittest, TestSetSettingByNameArray)
{
    bool result = cliSetSettingByName("array_unit_test = 50,-60,70");
    EXPECT_TRUE(result);

    // Verify the values were stored
    const uint16_t index = cliGetSettingIndex((char *)"array_unit_test", 15);
    EXPECT_LT(index, valueTableEntryCount);
    int8_t *data = (int8_t *)cliGetValuePointer(&valueTable[index]);
    EXPECT_EQ(50,  data[0]);
    EXPECT_EQ(-60, data[1]);
    EXPECT_EQ(70,  data[2]);
}

// Verifies cliSetSettingByName sets a string value.
TEST(CLIUnittest, TestSetSettingByNameString)
{
    bool result = cliSetSettingByName("str_unit_test = WORLD");
    EXPECT_TRUE(result);

    char buf[128];
    memset(buf, 0, sizeof(buf));
    int written = cliGetSettingByName("str_unit_test", buf, sizeof(buf));
    EXPECT_GT(written, 0);
    ASSERT_LT((size_t)written, sizeof(buf));
    buf[written] = '\0';
    EXPECT_STREQ("str_unit_test = WORLD", buf);
}

// Verifies cliSetSettingByName returns false for missing equals sign.
TEST(CLIUnittest, TestSetSettingByNameNoEquals)
{
    bool result = cliSetSettingByName("array_unit_test 1,2,3");
    EXPECT_FALSE(result);
}

// Verifies cliSetSettingByName returns false for nonexistent setting.
TEST(CLIUnittest, TestSetSettingByNameNotFound)
{
    bool result = cliSetSettingByName("nonexistent_setting = 42");
    EXPECT_FALSE(result);
}

// Verifies cliSetSettingByName rejects a partial array (fewer elements than length).
TEST(CLIUnittest, TestSetSettingByNamePartialArray)
{
    // First set to known values
    cliSetSettingByName("array_unit_test = 10,20,30");

    // Attempt partial update with only 1 of 3 elements
    bool result = cliSetSettingByName("array_unit_test = 99");
    EXPECT_FALSE(result);

    // Original values should be unchanged
    const uint16_t index = cliGetSettingIndex((char *)"array_unit_test", 15);
    EXPECT_LT(index, valueTableEntryCount);
    int8_t *data = (int8_t *)cliGetValuePointer(&valueTable[index]);
    EXPECT_EQ(10, data[0]);
    EXPECT_EQ(20, data[1]);
    EXPECT_EQ(30, data[2]);
}

// Verifies cliSetSettingByName returns false when value is empty.
TEST(CLIUnittest, TestSetSettingByNameEmptyValue)
{
    bool result = cliSetSettingByName("array_unit_test = ");
    EXPECT_FALSE(result);
}

static uint32_t getUnitTestU32(void)
{
    const uint16_t index = cliGetSettingIndex((char *)"u32_unit_test", 13);
    return *(uint32_t *)cliGetValuePointer(&valueTable[index]);
}

static int32_t getUnitTestI32(void)
{
    const uint16_t index = cliGetSettingIndex((char *)"i32_unit_test", 13);
    return *(int32_t *)cliGetValuePointer(&valueTable[index]);
}

// Verifies cliSetSettingByName accepts the full uint32 range and rejects
// values that do not fit, without wrapping or saturating.
TEST(CLIUnittest, TestSetSettingByNameUint32)
{
    EXPECT_TRUE(cliSetSettingByName("u32_unit_test = 4294967295"));
    EXPECT_EQ(4294967295u, getUnitTestU32());

    EXPECT_TRUE(cliSetSettingByName("u32_unit_test = 0"));
    EXPECT_EQ(0u, getUnitTestU32());

    EXPECT_TRUE(cliSetSettingByName("u32_unit_test = +7"));
    EXPECT_EQ(7u, getUnitTestU32());

    EXPECT_FALSE(cliSetSettingByName("u32_unit_test = 4294967296"));
    EXPECT_FALSE(cliSetSettingByName("u32_unit_test = 99999999999999999999"));
    EXPECT_FALSE(cliSetSettingByName("u32_unit_test = -1"));
    EXPECT_FALSE(cliSetSettingByName("u32_unit_test = 12a"));
    EXPECT_FALSE(cliSetSettingByName("u32_unit_test = 0x10"));
    EXPECT_FALSE(cliSetSettingByName("u32_unit_test = 1 2"));
    EXPECT_FALSE(cliSetSettingByName("u32_unit_test = +"));
    EXPECT_EQ(7u, getUnitTestU32());
}

// Verifies cliSetSettingByName enforces +/-d32Max for int32 settings and
// rejects values that overflow 32 bits.
TEST(CLIUnittest, TestSetSettingByNameInt32)
{
    EXPECT_TRUE(cliSetSettingByName("i32_unit_test = 1000000"));
    EXPECT_EQ(1000000, getUnitTestI32());

    EXPECT_TRUE(cliSetSettingByName("i32_unit_test = -1000000"));
    EXPECT_EQ(-1000000, getUnitTestI32());

    EXPECT_TRUE(cliSetSettingByName("i32_unit_test = +5"));
    EXPECT_EQ(5, getUnitTestI32());

    EXPECT_TRUE(cliSetSettingByName("i32_unit_test = -0"));
    EXPECT_EQ(0, getUnitTestI32());

    EXPECT_FALSE(cliSetSettingByName("i32_unit_test = 1000001"));
    EXPECT_FALSE(cliSetSettingByName("i32_unit_test = -1000001"));
    EXPECT_FALSE(cliSetSettingByName("i32_unit_test = 4294967296"));
    EXPECT_FALSE(cliSetSettingByName("i32_unit_test = -4294967296"));
    EXPECT_FALSE(cliSetSettingByName("i32_unit_test = 99999999999999999999"));
    EXPECT_FALSE(cliSetSettingByName("i32_unit_test = -"));
    EXPECT_FALSE(cliSetSettingByName("i32_unit_test = --5"));
    EXPECT_FALSE(cliSetSettingByName("i32_unit_test = 5-"));
    EXPECT_EQ(0, getUnitTestI32());
}

// Verifies cliSetSettingByName handles extra whitespace around '='.
TEST(CLIUnittest, TestSetSettingByNameWhitespace)
{
    bool result = cliSetSettingByName("array_unit_test   =   7, -8 , 9");
    EXPECT_TRUE(result);

    const uint16_t index = cliGetSettingIndex((char *)"array_unit_test", 15);
    EXPECT_LT(index, valueTableEntryCount);
    int8_t *data = (int8_t *)cliGetValuePointer(&valueTable[index]);
    EXPECT_EQ(7,  data[0]);
    EXPECT_EQ(-8, data[1]);
    EXPECT_EQ(9,  data[2]);
}

// Verifies cliGetSettingInfoByName returns metadata for an array setting.
TEST(CLIUnittest, TestGetSettingInfoByNameArray)
{
    char buf[512];
    memset(buf, 0, sizeof(buf));
    int totalLen = 0;

    int written = cliGetSettingInfoByName("array_unit_test", 0, buf, sizeof(buf), &totalLen);

    EXPECT_GT(written, 0);
    EXPECT_GT(totalLen, 0);
    ASSERT_LT((size_t)written, sizeof(buf));
    buf[written] = '\0';

    // Should contain PGN, type, and length info
    EXPECT_TRUE(strstr(buf, "pgn=") != NULL);
    EXPECT_TRUE(strstr(buf, "type=int8[]") != NULL);
    EXPECT_TRUE(strstr(buf, "length=3") != NULL);
    EXPECT_TRUE(strstr(buf, "default=") != NULL);
}

// Verifies cliGetSettingInfoByName returns metadata for a string setting.
TEST(CLIUnittest, TestGetSettingInfoByNameString)
{
    char buf[512];
    memset(buf, 0, sizeof(buf));
    int totalLen = 0;

    int written = cliGetSettingInfoByName("str_unit_test", 0, buf, sizeof(buf), &totalLen);

    EXPECT_GT(written, 0);
    ASSERT_LT((size_t)written, sizeof(buf));
    buf[written] = '\0';

    EXPECT_TRUE(strstr(buf, "type=string") != NULL);
    EXPECT_TRUE(strstr(buf, "maxlength=16") != NULL);
}

// Verifies cliGetSettingInfoByName returns -1 for nonexistent setting.
TEST(CLIUnittest, TestGetSettingInfoByNameNotFound)
{
    char buf[128];
    int totalLen = 0;
    int written = cliGetSettingInfoByName("nonexistent_setting", 0, buf, sizeof(buf), &totalLen);
    EXPECT_EQ(-1, written);
}

// Verifies the windowed offset feature of cliGetSettingInfoByName.
TEST(CLIUnittest, TestGetSettingInfoByNameOffset)
{
    char fullBuf[512];
    memset(fullBuf, 0, sizeof(fullBuf));
    int totalLen = 0;
    int fullWritten = cliGetSettingInfoByName("array_unit_test", 0, fullBuf, sizeof(fullBuf), &totalLen);
    EXPECT_GT(fullWritten, 0);

    // Read with an offset of 5 bytes
    char offsetBuf[512];
    memset(offsetBuf, 0, sizeof(offsetBuf));
    int totalLen2 = 0;
    int offsetWritten = cliGetSettingInfoByName("array_unit_test", 5, offsetBuf, sizeof(offsetBuf), &totalLen2);
    EXPECT_GT(offsetWritten, 0);
    EXPECT_EQ(totalLen, totalLen2); // total size should be the same regardless of offset

    // The offset buffer should match the full buffer starting at position 5
    ASSERT_GE(offsetWritten, 0);
    ASSERT_LE(5 + offsetWritten, fullWritten);
    EXPECT_EQ(0, memcmp(fullBuf + 5, offsetBuf, offsetWritten));
}

// Verifies that cliHelp does not dereference NULL when searching commands whose
// description field is NULL (e.g. flash_read, flash_write, play_sound).
// Prior to the fix, strcasestr(NULL, cmdline) was called for these entries,
// which is undefined behaviour and causes a SIGSEGV on hosted targets.
TEST(CLIUnittest, TestCliHelpNullDescription)
{
    // "address" appears in the *args* of flash_read/flash_write but not in their names,
    // and their descriptions are NULL — this is the exact case that triggered the UB.
    cliHelp("help", (char *)"address");

    // If we reach here without a crash/SIGSEGV the null guard is working.
    SUCCEED();
}

// The firmware and src/utils/gen-settings-absent.py must calculate the same hash,
// else absentSettingHashes[] does not find the names. The values come from the script.
TEST(CLIUnittest, TestSettingNameHashMatchesGenerator)
{
    EXPECT_EQ(0x527e, settingNameHash("osd_use_quick_menu", strlen("osd_use_quick_menu")));
    EXPECT_EQ(0x527e, settingNameHash("OSD_USE_QUICK_MENU", strlen("OSD_USE_QUICK_MENU")));
    EXPECT_EQ(0x59c2, settingNameHash("absent_unit_test = 1", strlen("absent_unit_test")));
}

// A setting that this build leaves out gives a note, not an error
TEST(CLIUnittest, TestCliSetAbsentSettingIsSkipped)
{
    char buf[64];

    cliOutputReset();
    cliExecuteCommand("set absent_unit_test = 1", buf, sizeof(buf));
    EXPECT_NE(nullptr, strstr(cliOutput, "# SKIPPED IN set: NOT IN THIS BUILD: absent_unit_test = 1"));
    EXPECT_EQ(nullptr, strstr(cliOutput, "###ERROR"));
}

// A name that is not a setting of any build is still an error
TEST(CLIUnittest, TestCliSetUnknownSettingIsError)
{
    char buf[64];

    cliOutputReset();
    cliExecuteCommand("set unknown_unit_test = 1", buf, sizeof(buf));
    EXPECT_NE(nullptr, strstr(cliOutput, "###ERROR IN set: INVALID NAME: unknown_unit_test = 1###"));
}
