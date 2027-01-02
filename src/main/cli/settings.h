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

#include <stdint.h>
#include <stdbool.h>
#include "pg/pg.h"

typedef enum {
    TABLE_OFF_ON = 0,
    TABLE_UNIT,
    TABLE_ALIGNMENT,
#ifdef USE_GPS
    TABLE_GPS_PROVIDER,
    TABLE_GPS_SBAS_MODE,
    TABLE_GPS_UBLOX_MODELS,
    TABLE_GPS_UBLOX_UTC_STANDARD,
#endif
#ifndef USE_WING
    TABLE_AP_YAW_MODE,
#endif
#if !defined(USE_WING) || ENABLE_FLIGHT_PLAN
    TABLE_AP_RX_LOSS_POLICY,
    TABLE_AP_GEOFENCE_ACTION,
#endif
#ifdef USE_GPS_RESCUE
    TABLE_GPS_RESCUE_SANITY_CHECK,
    TABLE_GPS_RESCUE_ALT_MODE,
#endif
#ifdef USE_BLACKBOX
    TABLE_BLACKBOX_DEVICE,
    TABLE_BLACKBOX_MODE,
    TABLE_BLACKBOX_SAMPLE_RATE,
#endif
    TABLE_CURRENT_METER,
    TABLE_VOLTAGE_METER,
#ifdef USE_SERVOS
    TABLE_GIMBAL_MODE,
#endif
#ifdef USE_SERIALRX
    TABLE_SERIAL_RX,
#endif
#ifdef USE_RX_SPI
    TABLE_RX_SPI,
#endif
    TABLE_GYRO_HARDWARE_LPF,
    TABLE_ACC_HARDWARE,
#ifdef USE_BARO
    TABLE_BARO_HARDWARE,
#endif
#ifdef USE_MAG
    TABLE_MAG_HARDWARE,
#endif
    TABLE_DEBUG,
    TABLE_MOTOR_PWM_PROTOCOL,
#ifdef USE_DSHOT_TELEMETRY
    TABLE_DSHOT_EDT,
#endif
    TABLE_GYRO_LPF_TYPE,
    TABLE_DTERM_LPF_TYPE,
    TABLE_FAILSAFE,
    TABLE_FAILSAFE_SWITCH_MODE,
    TABLE_CRASH_RECOVERY,
#ifdef USE_CAMERA_CONTROL
    TABLE_CAMERA_CONTROL_MODE,
#endif
    TABLE_BUS_TYPE,
#ifdef USE_MAX7456
    TABLE_MAX7456_CLOCK,
#endif
#ifdef USE_RX_FRSKY_SPI
    TABLE_RX_FRSKY_SPI_A1_SOURCE,
#endif
#ifdef USE_RANGEFINDER
    TABLE_RANGEFINDER_HARDWARE,
#endif
#ifdef USE_OPTICALFLOW
    TABLE_OPTICALFLOW_HARDWARE,
#endif
#ifdef USE_PITOT
    TABLE_PITOT_HARDWARE,
#endif
#ifdef USE_POSITION_HOLD
    TABLE_POSHOLD_SOURCE,
#endif
#ifdef USE_GYRO_OVERFLOW_CHECK
    TABLE_GYRO_OVERFLOW_CHECK,
#endif
    TABLE_RATES_TYPE,
#ifdef USE_OVERCLOCK
    TABLE_OVERCLOCK,
#endif
#ifdef USE_LED_STRIP
    TABLE_RGB_GRB,
#endif
    TABLE_THROTTLE_LIMIT_TYPE,
#if defined(USE_VIDEO_SYSTEM)
    TABLE_VIDEO_SYSTEM,
#endif
#if defined(USE_ITERM_RELAX)
    TABLE_ITERM_RELAX,
    TABLE_ITERM_RELAX_TYPE,
#endif
#ifdef USE_ACRO_TRAINER
    TABLE_ACRO_TRAINER_DEBUG,
#endif // USE_ACRO_TRAINER
#ifdef USE_RC_SMOOTHING_FILTER
    TABLE_RC_SMOOTHING_DEBUG,
#endif // USE_RC_SMOOTHING_FILTER
#ifdef USE_VTX_COMMON
    TABLE_VTX_LOW_POWER_DISARM,
#endif
#ifdef USE_SDCARD
    TABLE_SDCARD_MODE,
#endif
#ifdef USE_LAUNCH_CONTROL
    TABLE_LAUNCH_CONTROL_MODE,
#endif
    TABLE_TPA_MODE,
    TABLE_SPA_MODE,
#ifdef USE_LED_STRIP
    TABLE_LED_PROFILE,
    TABLE_LEDSTRIP_COLOR,
#endif
    TABLE_GYRO_FILTER_DEBUG,
    TABLE_POSITION_ALT_SOURCE,
    TABLE_OFF_ON_AUTO,
    TABLE_FEEDFORWARD_AVERAGING,
    TABLE_DSHOT_BITBANGED_TIMER,
    TABLE_OSD_DISPLAYPORT_DEVICE,
#ifdef USE_VTX_COMMON
    TABLE_VTX_TYPE,
#endif
#ifdef USE_OSD
    TABLE_OSD_LOGO_ON_ARMING,
#if ENABLE_OSD_CUSTOM_TEXT
    TABLE_OSD_CUSTOM_TEXT_TERMINATOR,
#endif
#endif
    TABLE_MIXER_TYPE,
    TABLE_SIMPLIFIED_TUNING_PIDS_MODE,
#ifdef USE_OSD
    TABLE_CMS_BACKGROUND,
#endif
#ifdef USE_RX_EXPRESSLRS
    TABLE_FREQ_DOMAIN,
#endif
#ifdef USE_ADVANCED_TPA
    TABLE_TPA_CURVE_TYPE,
#endif
#ifdef USE_WING
    TABLE_TPA_SPEED_TYPE,
    TABLE_YAW_TYPE,
    TABLE_LOITER_DIRECTION,
#endif // USE_WING
#ifdef USE_TRANSPONDER
    TABLE_TRANSPONDER_PROVIDER,
#endif
    TABLE_BAUD_RATE,
#ifdef USE_TELEMETRY
    TABLE_TELEMETRY_PROTOCOL,
#endif
#if ENABLE_MAVLINK_GCS_FAILSAFE
    TABLE_MAVLINK_GCS_FS_ACTION,
#endif
#if ENABLE_PSAS
    TABLE_PSAS_SPEED_CURVE_MODE,
    TABLE_PSAS_TRIM_ENTRY_MODE,
#endif
    LOOKUP_TABLE_COUNT
} lookupTableIndex_e;

typedef struct lookupTableEntry_s {
    const char * const *values;
    const uint8_t valueCount;
} lookupTableEntry_t;

#define VALUE_TYPE_OFFSET 0
#define VALUE_SECTION_OFFSET 3
#define VALUE_MODE_OFFSET 6

typedef enum {
    // value type, bits 0-2
    VAR_UINT8 = (0 << VALUE_TYPE_OFFSET),
    VAR_INT8 = (1 << VALUE_TYPE_OFFSET),
    VAR_UINT16 = (2 << VALUE_TYPE_OFFSET),
    VAR_INT16 = (3 << VALUE_TYPE_OFFSET),
    VAR_UINT32 = (4 << VALUE_TYPE_OFFSET),
    VAR_INT32 = (5 << VALUE_TYPE_OFFSET),

    // value section, bits 3-5
    MASTER_VALUE = (0 << VALUE_SECTION_OFFSET),
    PROFILE_VALUE = (1 << VALUE_SECTION_OFFSET),
    PROFILE_RATE_VALUE = (2 << VALUE_SECTION_OFFSET),
    HARDWARE_VALUE = (3 << VALUE_SECTION_OFFSET), // Part of the master section, but used for the hardware definition
    PROFILE_BATTERY_VALUE = (4 << VALUE_SECTION_OFFSET),
#if ENABLE_PSAS
    PROFILE_PSAS_VALUE = (5 << VALUE_SECTION_OFFSET),
#endif

    // value mode, bits 6-8
    MODE_DIRECT = (0 << VALUE_MODE_OFFSET),
    MODE_LOOKUP = (1 << VALUE_MODE_OFFSET),
    MODE_ARRAY = (2 << VALUE_MODE_OFFSET),
    MODE_BITSET = (3 << VALUE_MODE_OFFSET),
    MODE_STRING = (4 << VALUE_MODE_OFFSET),
    // Sparse enum shown by name.  A lookup table cannot index these, so the
    // owning subsystem supplies the name/value conversion via the registry
    // below and the setting stores the raw identifier.
    MODE_LOOKUP_IDENTIFIER = (5 << VALUE_MODE_OFFSET),
} cliValueFlag_e;

typedef enum {
    IDENTIFIER_LOOKUP_SERIAL_PORT = 0,
    IDENTIFIER_LOOKUP_COUNT
} identifierLookupIndex_e;

typedef struct identifierLookupEntry_s {
    const char *(*nameOf)(int value);              // NULL when the value is unknown
    bool (*valueOf)(const char *name, int *value);
    const char *(*nameAt)(unsigned index);         // enumeration, NULL past the end
} identifierLookupEntry_t;

extern const identifierLookupEntry_t identifierLookups[IDENTIFIER_LOOKUP_COUNT];

#define VALUE_TYPE_MASK (0x07)
#define VALUE_SECTION_MASK (0x38)
#define VALUE_MODE_MASK (0x1C0)

typedef struct cliMinMaxConfig_s {
    const int16_t min;
    const int16_t max;
} cliMinMaxConfig_t;

typedef struct cliMinMaxUnsignedConfig_s {
    const uint16_t min;
    const uint16_t max;
} cliMinMaxUnsignedConfig_t;

typedef struct cliLookupTableConfig_s {
    const lookupTableIndex_e tableIndex;
} cliLookupTableConfig_t;

typedef struct cliIdentifierLookupConfig_s {
    const uint8_t lookupIndex;                // identifierLookupIndex_e
} cliIdentifierLookupConfig_t;

typedef struct cliArrayLengthConfig_s {
    const uint8_t length;
} cliArrayLengthConfig_t;

typedef struct cliStringLengthConfig_s {
    const uint8_t minlength;
    const uint8_t maxlength;
    const uint8_t flags;
} cliStringLengthConfig_t;

#define STRING_FLAGS_NONE      (0)
#define STRING_FLAGS_WRITEONCE (1 << 0)

typedef union {
    cliLookupTableConfig_t lookup;            // used for MODE_LOOKUP excl. VAR_UINT32
    cliIdentifierLookupConfig_t identifier;   // used for MODE_LOOKUP_IDENTIFIER
    cliMinMaxConfig_t minmax;                 // used for MODE_DIRECT with signed parameters
    cliMinMaxUnsignedConfig_t minmaxUnsigned; // used for MODE_DIRECT with unsigned parameters
    cliArrayLengthConfig_t array;             // used for MODE_ARRAY
    cliStringLengthConfig_t string;           // used for MODE_STRING
    uint8_t bitpos;                           // used for MODE_BITSET
    uint32_t u32Max;                          // used for MODE_DIRECT with VAR_UINT32
    int32_t d32Max;                           // used for MODE_DIRECT with VAR_INT32
} cliValueConfig_t;

#ifdef __APPLE__
#define PTR_PACKING
#else
#define PTR_PACKING __attribute__((packed))
#endif

typedef struct clivalue_s {
    const char *name;
    const uint16_t type;                      // see cliValueFlag_e
    const cliValueConfig_t config;

    pgn_t pgn;
    uint16_t offset;
} PTR_PACKING clivalue_t;

extern const lookupTableEntry_t lookupTables[];

// An extra name accepted when a lookup setting is written by name (CLI `set`,
// MSP2_CLI_SETTING), e.g. an old name kept so that older CLI dumps still load.
// Never printed.
typedef struct lookupAlias_s {
    uint8_t tableIndex;
    uint8_t value;
    const char *name;
} lookupAlias_t;

#ifdef DSHOT_BITBANGED_TIMER_NAMES
#define USE_LOOKUP_ALIASES
extern const lookupAlias_t lookupAliases[];
extern const uint8_t lookupAliasCount;
#endif
extern const uint16_t valueTableEntryCount;

extern const clivalue_t valueTable[];

#if ENABLE_CLI_ABSENT_SETTINGS
extern const uint16_t absentSettingHashes[];
#endif
//extern const uint8_t lookupTablesEntryCount;


extern const char * const lookupTableLedstripColors[];

extern const char * const lookupTableRescueAltitudeMode[];

extern const char * const lookupTableItermRelax[];

extern const char * const lookupTableItermRelaxType[];

extern const char * const lookupTableOsdDisplayPortDevice[];

extern const char * const lookupTableFeedforwardAveraging[];

extern const char * const lookupTableOffOn[];

extern const char * const lookupTableSimplifiedTuningPidsMode[];

extern const char * const lookupTableMixerType[];

extern const char * const lookupTableCMSMenuBackgroundType[];

extern const char * const lookupTableThrottleLimitType[];
