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

#include "platform.h"
#include "build/build_config.h"
#include "common/time.h"
#include "pg/pg.h"

typedef enum BlackboxDevice {
    BLACKBOX_DEVICE_NONE = 0,
    BLACKBOX_DEVICE_FLASH = 1,
    BLACKBOX_DEVICE_SDCARD = 2,
    BLACKBOX_DEVICE_SERIAL = 3,
    BLACKBOX_DEVICE_VIRTUAL = 4,
} BlackboxDevice_e;

typedef enum BlackboxMode {
    BLACKBOX_MODE_NORMAL = 0,
    BLACKBOX_MODE_MOTOR_TEST,
    BLACKBOX_MODE_ALWAYS_ON
} BlackboxMode;

typedef enum BlackboxSampleRate { // Sample rate is 1/(2^BlackboxSampleRate)
    BLACKBOX_RATE_ONE = 0,
    BLACKBOX_RATE_HALF,
    BLACKBOX_RATE_QUARTER,
    BLACKBOX_RATE_8TH,
    BLACKBOX_RATE_16TH
} BlackboxSampleRate_e;

typedef enum FlightLogEvent {
    FLIGHT_LOG_EVENT_SYNC_BEEP = 0,
    FLIGHT_LOG_EVENT_AUTOTUNE_CYCLE_START = 10,   // UNUSED
    FLIGHT_LOG_EVENT_AUTOTUNE_CYCLE_RESULT = 11,  // UNUSED
    FLIGHT_LOG_EVENT_AUTOTUNE_TARGETS = 12,       // UNUSED
    FLIGHT_LOG_EVENT_INFLIGHT_ADJUSTMENT = 13,
    FLIGHT_LOG_EVENT_LOGGING_RESUME = 14,
    FLIGHT_LOG_EVENT_DISARM = 15,
    FLIGHT_LOG_EVENT_FLIGHTMODE = 30, // Add new event type for flight mode status.
    FLIGHT_LOG_EVENT_LOG_END = 255
} FlightLogEvent;

// Highest selectable blackbox_sample_rate; matches the last entry of
// lookupTableBlackboxSampleRate ("1/16") in cli/settings.c
#define BLACKBOX_SAMPLE_RATE_MAX 4

typedef struct blackboxConfig_s {
    uint32_t fields_disabled_mask;
    uint8_t sample_rate; // sample rate
    uint8_t device;
    uint8_t mode;
    uint8_t high_resolution;
    int8_t blackbox_uart;  // serialPortIdentifier_e; SERIAL_PORT_NONE = unassigned
    uint8_t blackbox_baud; // baudRate_e index for blackbox_uart
    uint32_t log_number_start; // SD card logs are numbered from here, or from the highest log on the card + 1 if that is higher
} blackboxConfig_t;

#define BLACKBOX_LOG_NUMBER_MAX 99999   // SD card log files are named LOG00001.BFL to LOG99999.BFL

PG_DECLARE(blackboxConfig_t, blackboxConfig);

union flightLogEventData_u;
void blackboxLogEvent(FlightLogEvent event, union flightLogEventData_u *data);

void blackboxInit(void);
void blackboxUpdate(timeUs_t currentTimeUs);
void blackboxSetStartDateTime(const char *dateTime, timeMs_t timeNowMs);
int blackboxCalculatePDenom(int rateNum, int rateDenom);
uint8_t blackboxGetRateDenom(void);
uint16_t blackboxGetPRatio(void);
uint8_t blackboxCalculateSampleRate(uint16_t pRatio);
void blackboxValidateConfig(void);
void blackboxFinish(void);
bool blackboxMayEditConfig(void);
#if defined(USE_ADRC) && defined(BLACKBOX_ADRC_TEST_HOOKS)
typedef struct blackboxAdrcTestState_s {
    int32_t pidSum[3];
    uint16_t commandedCollective;
    uint16_t appliedCollective;
    uint8_t state;
    uint32_t gateResetCount;
} blackboxAdrcTestState_t;

typedef struct blackboxAdrcFieldDefinitionTest_s {
    const char *name;
    int8_t fieldNameIndex;
    uint8_t isSigned;
    uint8_t Ipredict;
    uint8_t Iencode;
    uint8_t Ppredict;
    uint8_t Pencode;
} blackboxAdrcFieldDefinitionTest_t;

int blackboxGetAdrcFieldCountForTest(void);
bool blackboxGetAdrcFieldDefinitionForTest(int position, blackboxAdrcFieldDefinitionTest_t *result);
bool blackboxAdrcDebugConditionForTest(void);
void blackboxLoadAndWriteAdrcStateForTest(const blackboxAdrcTestState_t *previous);
void blackboxWriteAdrcIntraframeForTest(const blackboxAdrcTestState_t *state);
void blackboxWriteAdrcInterframeForTest(const blackboxAdrcTestState_t *current, const blackboxAdrcTestState_t *previous);
#endif
