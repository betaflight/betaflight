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

// SITL (software in the loop) simulator

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "common/utils.h"
#include "drivers/serial_uart_types.h"

#define TARGET_BOARD_IDENTIFIER "SITL"

// SITL bridge selector. Configs that target legacy bridges (X-Plane,
// RealFlight) define ENABLE_GAZEBO_BRIDGE=0 in config.h; otherwise default
// to Gazebo so the bare TARGET=SITL build behaves like the SITL_GAZEBO config.
#ifndef ENABLE_GAZEBO_BRIDGE
#define ENABLE_GAZEBO_BRIDGE  1
#endif

#if ENABLE_GAZEBO_BRIDGE
// The Gazebo iris model hovers at about 1530 us; with the 1275 us default the
// altitude controller's I term saturates and a guided take-off stops short of
// its target (7.4 m for 10 m).
#define AP_HOVER_THROTTLE_DEFAULT 1530U
#endif

#ifndef ENABLE_SITL_OSD
#define ENABLE_SITL_OSD       0
#endif

#ifndef ENABLE_SITL_REPLAY_CLOCK
#define ENABLE_SITL_REPLAY_CLOCK 0
#endif

#ifndef ENABLE_SITL_LOCALHOST_ONLY
#define ENABLE_SITL_LOCALHOST_ONLY 0
#endif

#define ENABLE_SIMULATOR_MULTITHREAD 1

#define SYSTEM_HSE_MHZ 0
#define DEFAULT_CPU_OVERCLOCK 1
#define DMA_RAM
#define DMA_RW_AXI
#define DMA_RAM_R
#define DMA_RAM_W
#define DMA_RAM_RW

#define DMA_DATA_ZERO_INIT
#define DMA_DATA
#define STATIC_DMA_DATA_AUTO

// SITL runs the real attitude estimator (Mahony + mag/COG fusion) against the
// virtual gyro/acc/mag feeds. Build with -DSITL_ATTITUDE_DIRECT to bypass it
// and set attitude straight from the FDM quaternion (legacy behaviour).
#if defined(SITL_ATTITUDE_DIRECT)
#undef USE_IMU_CALC
#endif

//#define ENABLE_SIMULATOR_ACC_SYNC 1
//#define ENABLE_SIMULATOR_GYRO_SYNC 1
//#define ENABLE_SIMULATOR_IMU_SYNC 1
//#define ENABLE_SIMULATOR_GYROPID_SYNC 1

// file name to save config
#define EEPROM_FILENAME "eeprom.bin"
#define CONFIG_IN_FILE
#ifndef ENABLE_EEPROM_GROUP_RECOVERY
#define ENABLE_EEPROM_GROUP_RECOVERY 1
#endif
#define EEPROM_SIZE     32768

#define U_ID_0 0
#define U_ID_1 1
#define U_ID_2 2

#undef TASK_GYROPID_DESIRED_PERIOD
#define TASK_GYROPID_DESIRED_PERIOD     100

#undef SCHEDULER_DELAY_LIMIT
#define SCHEDULER_DELAY_LIMIT           1

// OS preemption spikes must not peak-hold task duration estimates
// (see scheduler.h) or non-realtime tasks starve to a few hertz
#define TASK_EXEC_TIME_CLAMP_US         100

#define SCHED_GYRO_CATCH_UP_PERIODS     4

#define USE_VIRTUAL_LED

#define USE_ACC
#define USE_VIRTUAL_ACC

#define USE_GYRO
#define USE_VIRTUAL_GYRO
#define VIRTUAL_GYRO_SCALE GYRO_SCALE_2000DPS

#define USE_MAG
#define USE_VIRTUAL_MAG

#define USE_BARO
#define USE_VIRTUAL_BARO

// The simulator's battery voltage and current, read as an ADC (sitl_sensors.h)
#define USE_ADC

#define ENABLE_VIRTUAL_PITOT 1

#define USABLE_TIMER_CHANNEL_COUNT 0

#define USE_UART1
#define USE_UART2
#define USE_UART3
#define USE_UART4
#define USE_UART5
#define USE_UART6
#define USE_UART7
#define USE_UART8

#define ENABLE_RX_UDP           1

// DEFAULT_RX_FEATURE is picked by config/feature.h: FEATURE_RX_UDP when
// ENABLE_RX_UDP=1 (bare SITL / Gazebo), else FEATURE_RX_MSP. Configs that want
// MSP RX as the default (e.g. SITL_X_PLANE) override DEFAULT_RX_FEATURE.
#define DEFAULT_FEATURES        (FEATURE_GPS | FEATURE_TELEMETRY)

#define USE_GPS
#define USE_VIRTUAL_GPS
#define USE_ALTITUDE_HOLD
#define USE_POSITION_HOLD
#define USE_FLIGHT_PLAN

#define USE_TELEMETRY
#define USE_TELEMETRY_MAVLINK
// SITL is for testing: let a ground station arm and fly it over MAVLink, and
// test the GCS-loss failsafe. Arming still passes every arming check.
#define ENABLE_REMOTE_ARM 1
// a simulator can safely arm with the MSP link up
#define ENABLE_MSP_ARMING_DISABLE 0
// the host CPU load is not a flight controller load
#define SCHEDULER_MEASURE_SYSTEM_LOAD 0
#define ENABLE_MAVLINK_GCS_FAILSAFE 1
#define USE_SERIALRX
#define USE_SERIALRX_MAVLINK

#define USE_PARAMETER_GROUPS

#define USE_MSP_CLI_COMMAND

#ifndef USE_PWM_OUTPUT
#define USE_PWM_OUTPUT
#endif

#define USE_DSHOT
#ifndef ENABLE_SITL_RPM
#define ENABLE_SITL_RPM 0
#endif
#if ENABLE_SITL_RPM
#define USE_DSHOT_TELEMETRY
#ifndef ENABLE_DYNAMIC_DSHOT_TELEMETRY
#define ENABLE_DYNAMIC_DSHOT_TELEMETRY 1
#endif
#define USE_DSHOT_TELEMETRY_STATS
#define USE_RPM_FILTER
#endif // ENABLE_SITL_RPM
#define DEFAULT_MOTOR_PROTOCOL MOTOR_PROTOCOL_PWM

#define USE_BLACKBOX
#define USE_BLACKBOX_VIRTUAL

#undef USE_STACK_CHECK // I think SITL don't need this
#undef USE_GYRO_OVERFLOW_CHECK
#undef USE_YAW_SPIN_RECOVERY
#undef USE_GYRO_REGISTER_DUMP
#undef USE_DASHBOARD
#undef USE_TELEMETRY_LTM
#undef USE_VCP
#if ENABLE_SITL_OSD
// The USE_OSD block of common_pre.h, which runs before this file. HD only: no MAX7456.
#define USE_OSD
#define USE_OSD_HD
#define USE_CANVAS
#define USE_CMS
#define USE_CMS_FAILSAFE_MENU
#define USE_EXTENDED_CMS_MENUS
#define USE_MSP_DISPLAYPORT
#define USE_OSD_OVER_MSP_DISPLAYPORT
#define USE_OSD_ADJUSTMENTS
#define USE_OSD_PROFILES
#define USE_OSD_STICK_OVERLAY
#define USE_OSD_CUSTOM_TEXT
#if defined(USE_GPS) && defined(USE_ACC)
#ifndef USE_GPS_RESCUE
#define USE_GPS_RESCUE
#endif
#define USE_CMS_GPS_RESCUE_MENU
#endif
#else
#undef USE_OSD
#undef USE_CMS
#endif // ENABLE_SITL_OSD
#undef USE_RX_PPM
#undef USE_RX_PWM
#undef USE_SERIALRX_CRSF
#undef USE_SERIALRX_GHST
#undef USE_SERIALRX_IBUS
#undef USE_SERIALRX_SBUS
#undef USE_SERIALRX_SPEKTRUM
#undef USE_SERIALRX_SUMD
#undef USE_SERIALRX_SUMH
#undef USE_SERIALRX_XBUS
#undef USE_LED_STRIP
#undef USE_TELEMETRY_FRSKY_HUB
#undef USE_TELEMETRY_HOTT
#undef USE_TELEMETRY_SMARTPORT
#undef USE_RESOURCE_MGMT
#undef USE_TELEMETRY_CRSF
#undef USE_TELEMETRY_GHST
#undef USE_TELEMETRY_IBUS
#undef USE_TELEMETRY_JETIEXBUS
#undef USE_TELEMETRY_SRXL
#undef USE_SERIALRX_JETIEXBUS
#undef USE_VTX_COMMON
#undef USE_VTX_CONTROL
#undef USE_VTX_SMARTAUDIO
#undef USE_VTX_TRAMP
#undef USE_VTX_MSP
#undef USE_CAMERA_CONTROL
#undef USE_SERIAL_4WAY_BLHELI_BOOTLOADER
#undef USE_SERIAL_4WAY_SK_BOOTLOADER

#undef USE_I2C
#undef USE_SPI

#define TARGET_FLASH_SIZE 2048

#define DEFIO_NO_PORTS   // suppress 'no pins defined' warning

#define FLASH_PAGE_SIZE (0x400)

// belows are internal stuff

extern uint32_t SystemCoreClock;

typedef enum
{
    Mode_TEST = 0x0,
    Mode_Out_PP = 0x10
} GPIO_Mode;

typedef enum {RESET = 0, SET = !RESET} FlagStatus, ITStatus;
typedef enum {DISABLE = 0, ENABLE = !DISABLE} FunctionalState;
typedef enum {TEST_IRQ = 0 } IRQn_Type;

typedef struct {
    void* test;
} DMA_TypeDef;

typedef struct {
    void* test;
} DMA_Channel_TypeDef;

typedef struct {
    void* test;
} DMA_InitTypeDef;

uint8_t DMA_GetFlagStatus(void *);
void DMA_Cmd(DMA_Channel_TypeDef*, FunctionalState );
void DMA_ClearFlag(uint32_t);

struct spiResource_s;
struct quadSpiResource_s;
struct octoSpiResource_s;

#define USART1 ((usartResource_t *)0x0001)
#define USART2 ((usartResource_t *)0x0002)
#define USART3 ((usartResource_t *)0x0003)
#define USART4 ((usartResource_t *)0x0004)
#define USART5 ((usartResource_t *)0x0005)
#define USART6 ((usartResource_t *)0x0006)
#define USART7 ((usartResource_t *)0x0007)
#define USART8 ((usartResource_t *)0x0008)

#define UART4 ((usartResource_t *)0x0004)
#define UART5 ((usartResource_t *)0x0005)
#define UART7 ((usartResource_t *)0x0007)
#define UART8 ((usartResource_t *)0x0008)

#define SIMULATOR_MAX_RC_CHANNELS   16
#define SIMULATOR_MAX_PWM_CHANNELS  16

struct i2cResource_s;

typedef struct {
    double timestamp;                   // in seconds
    double imu_angular_velocity_rpy[3]; // rad/s -> range: +/- 8192; +/- 2000 deg/se
    double imu_linear_acceleration_xyz[3];    // m/s/s NED, body frame -> sim 1G = 9.80665, FC 1G = 256
    double imu_orientation_quat[4];     //w, x, y, z
    double velocity_xyz[3];             // m/s, earth frame. ENU (Ve, Vn, Vup) for virtual GPS mode (USE_VIRTUAL_GPS)!
    double position_xyz[3];             // meters, NED from origin. Longitude, Latitude, Altitude (ENU) for virtual GPS mode (USE_VIRTUAL_GPS)!
    double pressure;
    // Optional: a packet can stop after any field from here on
    double battery_voltage;             // V, < 0: not simulated
    double battery_current;             // A, < 0: not simulated
    double pitot_pressure;              // Pa, along the nose
    double magnetic_field_xyz[3];       // gauss, FRD body frame; 0, 0, 0: not simulated
#if ENABLE_SITL_RPM
    float motor_period_us[8];           // Electrical period in motor order, zero when stopped, NaN if unavailable
#endif // ENABLE_SITL_RPM
} fdm_packet;

#define FDM_PACKET_SIZE_BASIC offsetof(fdm_packet, battery_voltage)
#if ENABLE_SITL_RPM
#define FDM_PACKET_SIZE_LEGACY offsetof(fdm_packet, motor_period_us)
#else
#define FDM_PACKET_SIZE_LEGACY sizeof(fdm_packet)
#endif // ENABLE_SITL_RPM

typedef struct {
    double timestamp;                               // in seconds
    uint16_t channels[SIMULATOR_MAX_RC_CHANNELS];   // RC channels
    // Optional: a packet can stop after any field from here on
    float rssi;                                     // percent, < 0: not simulated
    float link_quality;                             // percent, < 0: not simulated
} rc_packet;

#define RC_PACKET_SIZE_BASIC offsetof(rc_packet, rssi)

typedef struct {
    float motor_speed[4];   // normal: [0.0, 1.0], 3D: [-1.0, 1.0], negative when reversed
} servo_packet;

typedef struct {
    uint16_t motorCount; // Count of motor in the PWM output.
    float pwm_output_raw[SIMULATOR_MAX_PWM_CHANNELS];   // Raw PWM from 1100 to 1900
} servo_packet_raw;

uint64_t nanos64_real(void);
uint64_t micros64_real(void);
uint64_t millis64_real(void);
void delayMicroseconds_real(uint32_t us);
#if ENABLE_SITL_REPLAY_CLOCK
void replayClockStep(bool waitForGrant);
#endif
uint64_t micros64(void);
uint64_t millis64(void);

int lockMainPID(void);

int targetParseArgs(int argc, char * argv[]);
#ifdef CONFIG_IN_FILE
const char *targetGetConfigFile(void);
#endif
