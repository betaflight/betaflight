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

#pragma once

#ifndef TARGET_BOARD_IDENTIFIER
#define TARGET_BOARD_IDENTIFIER "ES3A"
#endif

#define USE_UART0
#define USE_UART1
#define USE_UART2
#define UART_RX_BUFFER_SIZE 1024
#define UART_TX_BUFFER_SIZE 1024
#define UARTHARDWARE_MAX_PINS 8
#define UART_TRAIT_AF_PORT 1

#define USE_SPI
#define SPIDEV_COUNT 2
#define USE_SPI_DEVICE_0
#define USE_SPI_DEVICE_1
#define USE_SPI_DMA_ENABLE_LATE
#define MAX_SPI_PIN_SEL 4

#define USE_I2C
#define I2CDEV_COUNT 2
#define USE_I2C_DEVICE_0
#define USE_I2C_DEVICE_1

#define USE_VCP

// Dual-slot OTA firmware update: partition table with app0/app1 and otadata,
// updated over the CLI port (see ESP32/ota_esp32.c).
#ifndef ENABLE_OTA
#define ENABLE_OTA 1
#endif

// Dual-core: turn on the multicore API. Core 0 runs the FC and owns all
// interrupts/peripherals; core 1 (APP_CPU) is a compute-offload helper reached
// via multicoreExecute(). We do NOT define ENABLE_MULTICORE_INIT (the RP2350
// run-init-on-core1 policy): on ESP32 ets_isr_attach binds handlers to the
// calling core, so running init on core 1 would misroute our core-0 interrupts.
#define USE_MULTICORE

#undef USE_SOFTSERIAL1
#undef USE_SOFTSERIAL2
#undef USE_TRANSPONDER
#undef USE_FLASH
#undef USE_FLASH_CHIP
#undef USE_RCC

// Per-board config.h opts into USE_SDCARD / USE_SDCARD_SPI when the
// board carries an SPI SD socket; target.h stays MCU-shape only.

#ifndef DEFAULT_BLACKBOX_DEVICE
#define DEFAULT_BLACKBOX_DEVICE     BLACKBOX_DEVICE_SERIAL
#endif

// Config persisted in the on-board SPI flash. The region is mapped into the
// byte-accessible DROM window at runtime (see ESP32/config_flash.c) so the
// memory-mapped reads in config_eeprom.c resolve to flash; writes go through the
// ROM SPI-flash API with the caches suspended and core 1 stalled. The streamer
// writes 32-byte words (uint32_t-aligned), matching esp_rom_spiflash_write.
#define CONFIG_IN_FLASH
// Capability flag consumed in src/main (config_eeprom.c / config_streamer_impl.h):
// configFlashInit() maps the region into the readable window before mmapped reads.
#define ENABLE_CONFIG_FLASH_INIT
#define FLASH_CONFIG_STREAMER_BUFFER_SIZE 32
#define FLASH_CONFIG_BUFFER_TYPE          uint32_t
#define EEPROM_SIZE 32768

/* DMA Settings */
#undef USE_DMA_SPEC

// Unsupported features for ESP32 bring-up
#undef USE_RX_SPI
#undef USE_RX_PWM
#undef USE_RX_PPM
#undef USE_RX_CC2500
#undef USE_RX_EXPRESSLRS
#undef USE_RX_SX1280
#undef USE_SERIALRX_JETIEXBUS
#undef USE_SERIALRX_SUMD
#undef USE_SERIALRX_SUMH
#undef USE_SERIALRX_XBUS

// Spektrum requires USE_TIMER for bind support - deferred until timer driver exists
#undef USE_SERIALRX_SPEKTRUM

// Serial RX protocols enabled (UART-based, no special hardware needed):
//   CRSF        - enabled via common_pre.h (most common modern protocol)
//   S.BUS       - enabled via common_pre.h (hardware inversion supported)
//   GHST        - enabled via common_pre.h (ImmersionRC Ghost)
//   IBUS        - enabled via common_pre.h (FlySky)
//   FPORT       - enabled via common_pre.h (FrSky FPort)

#undef USE_TELEMETRY_FRSKY_HUB
#undef USE_TELEMETRY_HOTT
#undef USE_TELEMETRY_IBUS
#undef USE_TELEMETRY_IBUS_EXTENDED
#undef USE_TELEMETRY_JETIEXBUS
#undef USE_TELEMETRY_LTM
#undef USE_TELEMETRY_MAVLINK
#undef USE_TELEMETRY_SMARTPORT
#undef USE_TELEMETRY_SRXL

// Telemetry protocols enabled:
//   CRSF        - enabled via common_pre.h (paired with CRSF RX)
//   GHST        - enabled via common_pre.h (paired with GHST RX)

#undef USE_SERIAL_4WAY_BLHELI_INTERFACE
#undef USE_SERIAL_4WAY_BLHELI_BOOTLOADER
#undef USE_SERIAL_4WAY_SK_BOOTLOADER
#undef USE_MULTI_GYRO

// ---------------------------------------------------------------------------
// Board-specific bring-up defaults for the bare "lonely binary" TARGET build
// (make ESP32S3). For a unified board build (make CONFIG=<board>) USE_CONFIG
// is defined and this whole block is skipped: the per-board config.h under
// src/config/configs/ then supplies the sensors, bus pins, motors and LED.
// ---------------------------------------------------------------------------
#if !defined(USE_CONFIG)

// IMU: InvenSense MPU-9250 on SPI device 0 (FSPI). Wiring on the lonely binary
// (ESP32-S3 GPIO): SCK=GPIO12, MISO=GPIO13, MOSI=GPIO11, CS=GPIO10, INT=GPIO9.
// (USE_VIRTUAL_GYRO/ACC can be re-enabled instead for sensorless bring-up.)
#define USE_GYRO
#define USE_ACC
#define USE_GYRO_SPI_MPU9250
#define USE_ACC_SPI_MPU9250

#define SPI0_SCK_PIN            PA12
#define SPI0_SDI_PIN            PA13   // MISO
#define SPI0_SDO_PIN            PA11   // MOSI

#define GYRO_1_SPI_INSTANCE     SPI0
#define GYRO_1_CS_PIN           PA10
// Gyro data-ready EXTI (GPIO9). The MPU drives INT at 8kHz; the gyro runs in
// hardware-timed DMA mode (GYRO_EXTI_INT_DMA) - the EXTI ISR kicks an SPI-DMA
// read and the GDMA-completion ISR flags data-ready.
#define GYRO_1_EXTI_PIN         PA9
#define GYRO_1_ALIGN            CW0_DEG

// Run the PID loop at gyro_rate/4 (2kHz with the 8kHz MPU). The per-iteration
// cost on this port is high, so attempting a 1:1 (8kHz) PID loop overloads the
// scheduler; decimating to 2kHz keeps it within budget.
#define DEFAULT_PID_PROCESS_DENOM 4

// WS2812 addressable LED on GPIO48, used as a single status LED. The LED-strip
// feature is enabled by default so it acts as a status indicator out of reset.
#define LED_STRIP_PIN           PA48
#define DEFAULT_FEATURES        (FEATURE_LED_STRIP)
// A single WS2812 as a status indicator is glaring at full output; dim it.
#define LED_STRIP_DEFAULT_BRIGHTNESS 20
// Seed one onboard status LED so the WS2812 is actively driven out of reset
// (arm state: green disarmed / blue armed, blinking on warnings) rather than
// sitting at its uncontrolled bright-white power-on state. DEFINE_LED and the
// LED enums resolve in ledstrip.c, where this macro is expanded.
#define LED_STRIP_DEFAULT_LED0  DEFINE_LED(0, 0, 0, 0, LED_FUNCTION_ARM_STATE, LED_FLAG_OVERLAY(LED_OVERLAY_WARNING))

// PWM motor outputs (LEDC-driven), 4 motors for a quad. No DShot ESCs on the
// board yet, so default to standard PWM; DShot stays available and selectable
// via motor_pwm_protocol. Wiring (ESP32-S3 GPIO): M1=4, M2=5, M3=6, M4=7.
// Kept clear of the dedicated JTAG pins (GPIO39-42) so on-target debugging works.
#define DEFAULT_MOTOR_PROTOCOL  MOTOR_PROTOCOL_PWM
#define MOTOR1_PIN              PA4
#define MOTOR2_PIN              PA5
#define MOTOR3_PIN              PA6
#define MOTOR4_PIN              PA7

#endif // !defined(USE_CONFIG)

#undef USE_RANGEFINDER_HCSR04
#undef USE_MAG
#undef USE_MAG_HMC5883
#undef USE_MAG_SPI_HMC5883
#undef USE_VTX_RTC6705
#undef USE_VTX_RTC6705_SOFTSPI
#undef USE_SRXL
#undef USE_SPEKTRUM_BIND

#undef USE_MSP_DISPLAYPORT

#undef USE_DSHOT_BITBANG
#undef USE_DSHOT_TELEMETRY
#undef USE_ESC_SENSOR

#undef USE_VTX
#undef USE_VTX_TRAMP
#undef USE_VTX_SMARTAUDIO
#undef USE_SPEKTRUM_VTX_CONTROL
#undef USE_VTX_COMMON

#undef USE_RPM_LIMIT
#undef USE_OSD_HD

#undef USE_USB_MSC
