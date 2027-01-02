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

#include "build/version.h"

/*

    The purpose of this file is to enable / disable any firmware "gates" for features and drivers
    that require hardware resources that are either available or not available after the target.h
    has been processed.

    It should also be used to define anything that should be defined (and is required), but is not
    already, to some sort of defaults.

    CLOUD_BUILD and CORE_BUILD should not be referenced here.

    NOTE: for 4.5 we will be removing any conditions related to specific MCU types, instead
    these should be defined in the target.h or in a file that is imported by target.h (in the
    case of common settings for a given MCU group)

*/

// Platforms with custom internal ADC calibration supply the conversion functions.
#ifndef PLATFORM_TRAIT_ADC_INTERNAL_CONVERSION
#define PLATFORM_TRAIT_ADC_INTERNAL_CONVERSION 0
#endif

#ifndef SDIO_WRITE_CACHE_ATTRIBUTES
#define SDIO_WRITE_CACHE_ATTRIBUTES
#endif

#ifndef PLATFORM_NO_LIBC
#define PLATFORM_NO_LIBC 1
#endif

#if (__FPU_PRESENT == 1) && (__FPU_USED == 1)
#define DEFAULT_AUX_CHANNEL_COUNT       MAX_AUX_CHANNEL_COUNT
#else
#define DEFAULT_AUX_CHANNEL_COUNT       6
#endif

#ifndef FAST_CODE
#define FAST_CODE
#endif

#ifndef FAST_CODE_PREF
#define FAST_CODE_PREF  FAST_CODE
#endif

#ifndef FAST_CODE_NOINLINE
#define FAST_CODE_NOINLINE
#endif

// Large functions normally stay out of scarce fast RAM via
// FAST_CODE_NOINLINE.  Platforms with a larger measured budget may opt the
// small set of genuinely loop-critical functions back in.
#ifndef FAST_CODE_NOINLINE_CRITICAL
#define FAST_CODE_NOINLINE_CRITICAL FAST_CODE_NOINLINE
#endif

#ifndef CCM_CODE
#define CCM_CODE
#endif

#ifndef FAST_DATA
#define FAST_DATA
#endif

#ifndef FAST_DATA_ZERO_INIT
#define FAST_DATA_ZERO_INIT
#endif

/*
 * Active MMFLASH_* assignments — moved here from platform/platform.h
 * because target.h is included between platform.h and common_post.h, so
 * USE_FLASH_MEMORY_MAPPED set in target.h was invisible to platform.h's
 * conditional. Now that target.h has been processed, USE_FLASH_MEMORY_MAPPED
 * is reliably visible. Without this, the XSPI driver's
 * MMFLASH_CODE_NOINLINE annotations on octoSpiDisableMemoryMappedMode /
 * octoSpiEnableMemoryMappedMode / xspiTestEnableDisableMemoryMappedMode
 * silently expand to nothing — those functions land in XIP .text and die
 * the moment they disable memory-mapped mode mid-execution (next
 * instruction fetch from disabled XSPI hangs the chip silently).
 */
#if defined(USE_FLASH_MEMORY_MAPPED)
#if !defined(USE_RAM_CODE)
#define USE_RAM_CODE
#endif
#if !defined(RAM_CODE)
#define RAM_CODE                   __attribute__((section(".ram_code")))
#endif
#define MMFLASH_CODE               RAM_CODE
#define MMFLASH_CODE_NOINLINE      RAM_CODE NOINLINE
#define MMFLASH_DATA               FAST_DATA
#define MMFLASH_DATA_ZERO_INIT     FAST_DATA_ZERO_INIT
#endif

#ifndef RAM_CODE
#define RAM_CODE
#endif

#ifndef MMFLASH_CODE
#define MMFLASH_CODE
#endif

#ifndef MMFLASH_CODE_NOINLINE
#define MMFLASH_CODE_NOINLINE
#endif

#ifndef MMFLASH_DATA
#define MMFLASH_DATA
#endif

#ifndef MMFLASH_DATA_ZERO_INIT
#define MMFLASH_DATA_ZERO_INIT
#endif

/*
    BEGIN HARDWARE INCLUSIONS

    Simplified options for the moment, i.e. adding USE_MAG or USE_BARO and the entire driver suite is added.
    In the future we can move to specific drivers being added only - to save flash space.
*/

// normalize serial ports definitions
#include "serial_post.h"

// Analog Devices ADIS1657x accgyro. Defaulted here, ahead of the device checks
// below, because they test it. A board config opts in with
// ENABLE_ACCGYRO_ADIS1657X=1; that brings in the driver and its detection entry.
#if !defined(ENABLE_ACCGYRO_ADIS1657X)
#define ENABLE_ACCGYRO_ADIS1657X 0
#endif

#if defined(USE_ACC) \
    && !defined(USE_ACC_MPU6000) \
    && !defined(USE_ACC_MPU6050) \
    && !defined(USE_ACC_MPU6500) \
    && !defined(USE_ACCGYRO_BMI160) \
    && !defined(USE_ACCGYRO_BMI270) \
    && !defined(USE_ACCGYRO_BMI423) \
    && !defined(USE_ACC_SPI_ICM20602) \
    && !defined(USE_ACC_SPI_ICM20649) \
    && !defined(USE_ACC_SPI_ICM20689) \
    && !defined(USE_ACC_SPI_ICM42605) \
    && !defined(USE_ACCGYRO_ICM40609D) \
    && !defined(USE_ACCGYRO_ICM42622P) \
    && !defined(USE_ACCGYRO_ICM42686P) \
    && !defined(USE_ACC_SPI_ICM42688P) \
    && !defined(USE_ACCGYRO_ICM56686) \
    && !defined(USE_ACCGYRO_ICM45686) \
    && !defined(USE_ACCGYRO_ICM45605) \
    && !defined(USE_ACCGYRO_LSM6DSO) \
    && !defined(USE_ACCGYRO_LSM6DSV16X) \
    && !defined(USE_ACCGYRO_LSM6DSV32X) \
    && !defined(USE_ACCGYRO_LSM6DSK320X) \
    && !defined(USE_ACC_SPI_MPU6000) \
    && !defined(USE_ACC_SPI_MPU6500) \
    && !defined(USE_ACC_SPI_MPU9250) \
    && !defined(USE_ACCGYRO_IIM42652) \
    && !defined(USE_ACCGYRO_IIM42653) \
    && !ENABLE_ACCGYRO_ADIS1657X \
    && !defined(USE_VIRTUAL_ACC)
#error At least one USE_ACC device definition required
#endif

#if defined(USE_GYRO) \
    && !defined(USE_GYRO_MPU6050) \
    && !defined(USE_GYRO_MPU6500) \
    && !defined(USE_ACCGYRO_BMI160) \
    && !defined(USE_ACCGYRO_BMI270) \
    && !defined(USE_ACCGYRO_BMI423) \
    && !defined(USE_GYRO_SPI_ICM20602) \
    && !defined(USE_GYRO_SPI_ICM20649) \
    && !defined(USE_GYRO_SPI_ICM20689) \
    && !defined(USE_GYRO_SPI_ICM42605) \
    && !defined(USE_ACCGYRO_ICM42622P) \
    && !defined(USE_ACCGYRO_ICM42686P) \
    && !defined(USE_GYRO_SPI_ICM42688P) \
    && !defined(USE_ACCGYRO_ICM45686) \
    && !defined(USE_ACCGYRO_ICM56686) \
    && !defined(USE_ACCGYRO_ICM45605) \
    && !defined(USE_ACCGYRO_ICM40609D) \
    && !defined(USE_ACCGYRO_LSM6DSO) \
    && !defined(USE_ACCGYRO_LSM6DSV16X) \
    && !defined(USE_ACCGYRO_LSM6DSV32X) \
    && !defined(USE_ACCGYRO_LSM6DSK320X) \
    && !defined(USE_GYRO_SPI_MPU6000) \
    && !defined(USE_GYRO_SPI_MPU6500) \
    && !defined(USE_GYRO_SPI_MPU9250) \
    && !defined(USE_ACCGYRO_IIM42652) \
    && !defined(USE_ACCGYRO_IIM42653) \
    && !ENABLE_ACCGYRO_ADIS1657X \
    && !defined(USE_VIRTUAL_GYRO)
#error At least one USE_GYRO device definition required
#endif

#if defined(USE_MAG) && !defined(USE_VIRTUAL_MAG)

#ifndef USE_MAG_DATA_READY_SIGNAL
#define USE_MAG_DATA_READY_SIGNAL
#endif
#ifndef USE_MAG_HMC5883
#define USE_MAG_HMC5883
#endif
#ifndef USE_MAG_SPI_HMC5883
#define USE_MAG_SPI_HMC5883
#endif
#ifndef USE_MAG_QMC5883
#define USE_MAG_QMC5883
#endif
#ifdef USE_MAG_QMC5883
#ifndef USE_MAG_QMC5883L
#define USE_MAG_QMC5883L
#endif
#ifndef USE_MAG_QMC5883P
#define USE_MAG_QMC5883P
#endif
#endif
#ifndef USE_MAG_LIS2MDL
#define USE_MAG_LIS2MDL
#endif
#ifndef USE_MAG_LIS3MDL
#define USE_MAG_LIS3MDL
#endif
#ifndef USE_MAG_AK8963
#define USE_MAG_AK8963
#endif
#ifndef USE_MAG_MPU925X_AK8963
#define USE_MAG_MPU925X_AK8963
#endif
#ifndef USE_MAG_SPI_AK8963
#define USE_MAG_SPI_AK8963
#endif
#ifndef USE_MAG_AK8975
#define USE_MAG_AK8975
#endif
#ifndef USE_MAG_IST8310
#define USE_MAG_IST8310
#endif
#ifndef USE_MAG_MMC560X
#define USE_MAG_MMC560X
#endif
#ifndef USE_MAG_BMM350
#define USE_MAG_BMM350
#endif
#ifndef USE_MAG_AK9916
#define USE_MAG_AK9916
#endif

#endif // END MAG HW defines

#if defined(USE_RANGEFINDER)

#ifndef USE_RANGEFINDER_HCSR04
#define USE_RANGEFINDER_HCSR04
#endif
#ifndef USE_RANGEFINDER_TF
#define USE_RANGEFINDER_TF
#endif
#ifndef USE_RANGEFINDER_MT
#define USE_RANGEFINDER_MT
#endif
#ifndef USE_RANGEFINDER_NOOPLOOP
#define USE_RANGEFINDER_NOOPLOOP
#endif
#ifndef USE_RANGEFINDER_UPT1
#define USE_RANGEFINDER_UPT1
#endif
#ifndef USE_RANGEFINDER_PB04
#define USE_RANGEFINDER_PB04
#endif

#endif // USE_RANGEFINDER

#if defined(USE_OPTICALFLOW)

#ifndef USE_OPTICALFLOW_MT
#define USE_OPTICALFLOW_MT
#endif
#ifndef USE_OPTICALFLOW_UPT1
#define USE_OPTICALFLOW_UPT1
#endif
#ifndef USE_OPTICALFLOW_PB04
#define USE_OPTICALFLOW_PB04
#endif

#endif // USE_OPTICALFLOW

#if defined(USE_PITOT) && defined(USE_I2C)

#ifndef USE_PITOT_MS4525
#define USE_PITOT_MS4525
#endif

#endif // USE_PITOT

// SPI RX: only MCUs with existing on-board SPI receiver boards opt in via
// ENABLE_RX_SPI in target.h. New boards must use a UART receiver, so new
// platforms should not enable it. Board configs and cloud builds still select
// SPI RX explicitly with USE_RX_SPI / USE_RX_CC2500 / USE_RX_EXPRESSLRS.
#if !defined(ENABLE_RX_SPI)
#if defined(USE_RX_SPI) || defined(USE_RX_CC2500) || defined(USE_RX_EXPRESSLRS)
#define ENABLE_RX_SPI 1
#else
#define ENABLE_RX_SPI 0
#endif
#endif

// No board uses the SX127x (900 MHz ExpressLRS) SPI receiver, so it is left out
// of generic builds unless a target opts in via ENABLE_RX_SX127X in target.h.
#if !defined(ENABLE_RX_SX127X)
#if defined(USE_RX_SX127X)
#define ENABLE_RX_SX127X 1
#else
#define ENABLE_RX_SX127X 0
#endif
#endif

#if ENABLE_RX_SPI && !defined(CLOUD_BUILD) && !defined(USE_CONFIG) && !defined(HOSTED_BUILD) && !defined(USE_RX_SPI)
#define USE_RX_SPI
#define USE_RX_CC2500
#define USE_RX_EXPRESSLRS
#define USE_RX_SX1280
#if ENABLE_RX_SX127X
#define USE_RX_SX127X
#endif
#endif

#if defined(USE_RX_CC2500)

#if !defined(USE_RX_SPI)
#define USE_RX_SPI
#endif

#define USE_RX_CC2500_SPI_PA_LNA
#define USE_RX_CC2500_SPI_DIVERSITY

#define USE_RX_SFHSS_SPI
#define USE_RX_REDPINE_SPI

#define USE_RX_FRSKY_SPI_D
#define USE_RX_FRSKY_SPI_X
#define USE_RX_FRSKY_SPI
#define USE_RX_FRSKY_SPI_TELEMETRY

#define USE_RX_FLYSKY
#define USE_RX_FLYSKY_SPI_LED
#define USE_RX_SPEKTRUM
#define USE_RX_SPEKTRUM_TELEMETRY

#endif // defined(USE_RX_CC2500)

#if defined(CAMERA_CONTROL_PIN) && defined(USE_OSD_SD) && !defined(USE_CAMERA_CONTROL)
#define USE_CAMERA_CONTROL
#endif

/* END HARDWARE INCLUSIONS */

#if defined(USE_VTX_RTC6705_SOFTSPI)
#define USE_VTX_RTC6705
#endif

#ifndef USE_ESC_SENSOR
#undef USE_ESC_SENSOR_TELEMETRY
#endif

// XXX Followup implicit dependencies among DASHBOARD, display_xxx and USE_I2C.
// XXX This should eventually be cleaned up.
#ifndef USE_I2C
#undef USE_I2C_OLED_DISPLAY
#undef USE_DASHBOARD
#else
#ifdef USE_DASHBOARD
#define USE_I2C_OLED_DISPLAY
#endif
#endif

// Remove USE_BARO_BMP280 and USE_BARO_MS5611 if USE_I2C is not defined.
#if !defined(USE_I2C)
#if defined(USE_BARO_BMP280)
#undef USE_BARO_BMP280
#endif
#if defined(USE_BARO_MS5611)
#undef USE_BARO_MS5611
#endif
#endif

// The flight plan flies its waypoints via GPS. Placed ahead of every USE_GPS
// consumer (VARIO below, the !USE_GPS subfeature cleanup, and the GPS secondary
// defines) so all of them see the derived USE_GPS.
#if defined(USE_FLIGHT_PLAN) && !defined(USE_GPS)
#define USE_GPS
#endif

// Add VARIO if BARO or GPS is defined. Remove when none defined.
#if defined(USE_BARO) || defined(USE_GPS)
#ifndef USE_VARIO
#define USE_VARIO
#endif
#else
#undef USE_VARIO
#endif

#if !defined(USE_SERIALRX)
#undef USE_SERIALRX_CRSF
#undef USE_SERIALRX_GHST
#undef USE_SERIALRX_IBUS
#undef USE_SERIALRX_JETIEXBUS
#undef USE_SERIALRX_SBUS
#undef USE_SERIALRX_SPEKTRUM
#undef USE_SERIALRX_SUMD
#undef USE_SERIALRX_SUMH
#undef USE_SERIALRX_XBUS
#undef USE_SERIALRX_FPORT
#undef USE_SERIALRX_MAVLINK
#endif

#if !defined(USE_TELEMETRY)
#undef USE_TELEMETRY_CRSF
#undef USE_TELEMETRY_GHST
#undef USE_TELEMETRY_FRSKY_HUB
#undef USE_TELEMETRY_HOTT
#undef USE_TELEMETRY_IBUS
#undef USE_TELEMETRY_IBUS_EXTENDED
#undef USE_TELEMETRY_JETIEXBUS
#undef USE_TELEMETRY_LTM
#undef USE_TELEMETRY_MAVLINK
#undef USE_TELEMETRY_SMARTPORT
#undef USE_TELEMETRY_SRXL
#endif

#ifdef USE_SERIALRX_FPORT
#ifndef USE_TELEMETRY
#define USE_TELEMETRY
#endif
#ifndef USE_TELEMETRY_SMARTPORT
#define USE_TELEMETRY_SMARTPORT
#endif
#endif

#if defined(USE_TELEMETRY_IBUS_EXTENDED) && !defined(USE_TELEMETRY_IBUS)
#ifndef USE_TELEMETRY
#define USE_TELEMETRY
#endif
#define USE_TELEMETRY_IBUS
#endif

#ifdef USE_SERIALRX_JETIEXBUS
#ifndef USE_TELEMETRY
#define USE_TELEMETRY
#endif
#ifndef USE_TELEMETRY_JETIEXBUS
#define USE_TELEMETRY_JETIEXBUS
#endif
#endif // USE_SERIALRX_JETIEXBUS

#if !defined(USE_SERIALRX_CRSF)
#undef USE_TELEMETRY_CRSF
#undef USE_CRSF_LINK_STATISTICS
#undef USE_CRSF_V3
#undef USE_CRSF_ACCGYRO_TELEMETRY
#endif

#if !defined(USE_RX_EXPRESSLRS) && !defined(USE_SERIALRX_CRSF) && !defined(USE_SERIALRX_MAVLINK)
#undef USE_RX_RSSI_DBM
#endif

#if !defined(USE_SERIALRX_GHST)
#undef USE_TELEMETRY_GHST
#endif

#if !defined(USE_TELEMETRY_CRSF) || !defined(USE_CMS)
#undef USE_CRSF_CMS_TELEMETRY
#endif

#if !defined(USE_TELEMETRY_CRSF)
#undef USE_CRSF_V3
#undef USE_CRSF_ACCGYRO_TELEMETRY
#endif

#if !defined(USE_CRSF_V3)
#undef USE_CRSF_ACCGYRO_TELEMETRY
#endif

#if !defined(USE_SERIALRX_JETIEXBUS)
#undef USE_TELEMETRY_JETIEXBUS
#endif

#if !defined(USE_TELEMETRY_IBUS)
#undef USE_TELEMETRY_IBUS_EXTENDED
#endif

// If USE_SERIALRX_SPEKTRUM or SERIALRX_SRXL2 was dropped by a target, drop all related options
#if !defined(USE_SERIALRX_SPEKTRUM) && !defined(USE_SERIALRX_SRXL2)
#undef USE_SPEKTRUM_BIND
#undef USE_SPEKTRUM_BIND_PLUG
#undef USE_SPEKTRUM_REAL_RSSI
#undef USE_SPEKTRUM_VIRTUAL_RSSI
#undef USE_SPEKTRUM_RSSI_PERCENT_CONVERSION
#undef USE_SPEKTRUM_VTX_CONTROL
#undef USE_SPEKTRUM_VTX_TELEMETRY
#undef USE_TELEMETRY_SRXL
#endif // !defined(USE_SERIALRX_SPEKTRUM) && !defined(USE_SERIALRX_SRXL2)

#if !defined(USE_CMS) || !defined(USE_TELEMETRY_SRXL)
#undef USE_SPEKTRUM_CMS_TELEMETRY
#endif

#if defined(USE_SERIALRX_SBUS) || defined(USE_SERIALRX_FPORT)
#if !defined(USE_SBUS_CHANNELS)
#define USE_SBUS_CHANNELS
#endif
#endif

#if !defined(USE_TELEMETRY_SMARTPORT) && !defined(USE_TELEMETRY_CRSF) && !defined(USE_TELEMETRY_GHST)
#undef USE_MSP_OVER_TELEMETRY
#endif

#if defined(USE_MSP_CLI_COMMAND) && !defined(USE_CLI)
#undef USE_MSP_CLI_COMMAND
#endif
#if defined(USE_MSP_CLI_COMMAND) && !defined(MSP_CLI_COMMAND_BUFFER_SIZE)
#define MSP_CLI_COMMAND_BUFFER_SIZE 2048
#endif

#if !defined(USE_RX_MSP) && defined(USE_RX_MSP_OVERRIDE)
#undef USE_RX_MSP_OVERRIDE
#endif

/* If either VTX_CONTROL or VTX_COMMON is undefined then remove common code and device drivers */
#if !defined(USE_VTX_COMMON) || !defined(USE_VTX_CONTROL)
#undef USE_VTX_COMMON
#undef USE_VTX_CONTROL
#undef USE_VTX_TRAMP
#undef USE_VTX_SMARTAUDIO
#undef USE_VTX_TABLE
#undef USE_VTX_MSP
#endif

// Some target doesn't define USE_ADC which USE_ADC_INTERNAL depends on
#ifndef USE_ADC
#undef USE_ADC_INTERNAL
#endif

#if (defined(USE_SDCARD) || defined(USE_FLASH)) && !defined(USE_BLACKBOX)
#define USE_BLACKBOX
#endif

#ifdef USE_FLASH
#if !defined(USE_FLASH_TOOLS)
#define USE_FLASH_TOOLS
#endif
#if !defined(USE_FLASHFS)
#define USE_FLASHFS
#endif
#endif

#if (defined(USE_FLASH_W25M512) || defined(USE_FLASH_W25Q128FV) || defined(USE_FLASH_PY25Q128HA)) && !defined(USE_FLASH_M25P16)
#define USE_FLASH_M25P16
#endif

#if defined(USE_FLASH_W25M02G) && !defined(USE_FLASH_W25N01G)
#define USE_FLASH_W25N01G
#endif

#if defined(USE_FLASH_W25N02K) || defined(USE_FLASH_W25N01G)
#define USE_FLASH_W25N
#endif

#if (defined(USE_FLASH_M25P16) || defined(USE_FLASH_W25N)) && !defined(USE_FLASH_W25M)
#define USE_FLASH_W25M
#endif

#if defined(USE_FLASH_M25P16) || defined(USE_FLASH_FM25V02A) || defined(USE_FLASH_W25M) || defined(USE_FLASH_W25N) || defined(USE_FLASH_W25Q128FV) || defined(USE_FLASH_MX66UW1G45G)
#if !defined(USE_FLASH_CHIP)
#define USE_FLASH_CHIP
#endif
#endif

#if defined(USE_SPI) && (defined(USE_FLASH_M25P16) || defined(USE_FLASH_FM25V02A) || defined(USE_FLASH_W25M512) || defined(USE_FLASH_W25N) || defined(USE_FLASH_W25M02G))
#if !defined(USE_FLASH_SPI)
#define USE_FLASH_SPI
#endif
#endif

#if defined(USE_QUADSPI) && (defined(USE_FLASH_W25Q128FV) || defined(USE_FLASH_W25N) || defined(USE_FLASH_MT29F))
#if !defined(USE_FLASH_QUADSPI)
#define USE_FLASH_QUADSPI
#endif
#endif

#if defined(USE_OCTOSPI) && (defined(USE_FLASH_W25Q128FV) || defined(USE_FLASH_MX66UW1G45G))
#if !defined(USE_FLASH_OCTOSPI)
#define USE_FLASH_OCTOSPI
#endif
#endif

#ifndef USE_FLASH_CHIP
#undef USE_FLASH_TOOLS
#undef USE_FLASHFS
#endif

#if (!defined(USE_SDCARD) && !defined(USE_FLASHFS)) || !defined(USE_BLACKBOX)
#undef USE_USB_MSC
#endif

#if !defined(USE_SDCARD)
#undef USE_SDCARD_SDIO
#undef USE_SDCARD_SPI
#endif

#if !defined(USE_VCP)
#undef USE_USB_CDC_HID
#undef USE_USB_MSC
#endif

#if defined(USE_USB_CDC_HID) || defined(USE_USB_MSC)
#define USE_USB_ADVANCED_PROFILES
#endif

#if !defined(USE_OSD)
#undef USE_RX_LINK_QUALITY_INFO
#undef USE_OSD_PROFILES
#undef USE_OSD_STICK_OVERLAY
#undef USE_RX_LINK_UPLINK_POWER
#endif

// Older ACC/GYRO sensors use MPU6500 driver
#if !defined(USE_ACC_MPU6500) && (defined(USE_ACC_ICM20601) || defined(USE_ACC_ICM20602) || defined(USE_ACC_ICM20608G))
#define USE_ACC_MPU6500
#endif
#if !defined(USE_ACC_SPI_MPU6500) && (defined(USE_ACC_SPI_MPU9250) || defined(USE_ACC_SPI_ICM20601) || defined(USE_ACC_SPI_ICM20602) || defined(USE_ACC_SPI_ICM20608G))
#define USE_ACC_SPI_MPU6500
#endif
#if !defined(USE_GYRO_MPU6500) && (defined(USE_GYRO_ICM20601) || defined(USE_GYRO_ICM20602) || defined(USE_GYRO_ICM20608G))
#define USE_GYRO_MPU6500
#endif
#if !defined(USE_GYRO_SPI_MPU6500) && (defined(USE_GYRO_SPI_ICM20601) || defined(USE_GYRO_SPI_ICM20602) || defined(USE_GYRO_SPI_ICM20608G))
#define USE_GYRO_SPI_MPU6500
#endif

// Generate USE_SPI_GYRO
#if defined(USE_GYRO_SPI_ICM20689) || defined(USE_GYRO_SPI_MPU6000) || defined(USE_GYRO_SPI_MPU6500) || defined(USE_GYRO_SPI_MPU9250) \
    || defined(USE_GYRO_L3GD20) || defined(USE_ACCGYRO_BMI160) || defined(USE_ACCGYRO_BMI270) || defined(USE_ACCGYRO_BMI423) \
    || defined(USE_GYRO_SPI_ICM42605) || defined(USE_ACCGYRO_ICM42622P) || defined(USE_ACCGYRO_ICM42686P) || defined(USE_GYRO_SPI_ICM42688P) \
    || defined(USE_ACCGYRO_ICM56686) \
    || defined(USE_ACCGYRO_ICM40609D) || defined(USE_ACCGYRO_ICM45605) || defined(USE_ACCGYRO_ICM45686) \
    || defined(USE_ACCGYRO_IIM42652) || defined(USE_ACCGYRO_IIM42653) \
    || defined(USE_ACCGYRO_LSM6DSV16X) || defined(USE_ACCGYRO_LSM6DSV32X) || defined(USE_ACCGYRO_LSM6DSO) || defined(USE_ACCGYRO_LSM6DSK320X) \
    || ENABLE_ACCGYRO_ADIS1657X
#ifndef USE_SPI_GYRO
#define USE_SPI_GYRO
#endif
#endif

#if (TARGET_FLASH_SIZE > 128) && (defined(USE_GYRO_SPI_ICM20601) || defined(USE_GYRO_SPI_ICM20689) || defined(USE_GYRO_SPI_MPU6500))
#define USE_GYRO_SLEW_LIMITER
#endif

#ifndef USE_ACC
#define USE_ACC
#endif

#ifndef USE_GYRO
#define USE_GYRO
#endif

// CX10 is a special case of SPI RX which requires XN297
#if defined(USE_RX_CX10)
#define USE_RX_XN297
#endif

// Setup crystal frequency on F4 for backward compatibility
// Should be set to zero for generic targets to ensure USB is working
// when unconfigured for targets with non-standard crystal.
// Can be set at runtime with with CLI parameter 'system_hse_mhz'.
#ifndef SYSTEM_HSE_MHZ
#define SYSTEM_HSE_MHZ 0
#endif

#ifndef USE_BLACKBOX
#undef USE_USB_MSC
#endif

#if (!defined(USE_FLASHFS) || !defined(USE_RTC_TIME) || !defined(USE_USB_MSC) || !defined(USE_PERSISTENT_OBJECTS))
#undef USE_PERSISTENT_MSC_RTC
#endif

#if !defined(USE_SERIAL_4WAY_BLHELI_BOOTLOADER) && !defined(USE_SERIAL_4WAY_SK_BOOTLOADER)
#undef  USE_SERIAL_4WAY_BLHELI_INTERFACE
#elif !defined(USE_SERIAL_4WAY_BLHELI_INTERFACE) && (defined(USE_SERIAL_4WAY_BLHELI_BOOTLOADER) || defined(USE_SERIAL_4WAY_SK_BOOTLOADER))
#ifndef USE_SERIAL_4WAY_BLHELI_INTERFACE
#define USE_SERIAL_4WAY_BLHELI_INTERFACE
#endif
#endif

#if defined(USE_RX_PWM) || defined(USE_DSHOT) || defined(USE_LED_STRIP) || defined(USE_TRANSPONDER) || defined(USE_BEEPER) || defined(USE_SERIAL_4WAY_BLHELI_INTERFACE) || defined(USE_GYRO_CLKIN)
#ifndef USE_PWM_OUTPUT
#define USE_PWM_OUTPUT
#endif
#endif

#if !defined(USE_LED_STRIP)
#undef USE_LED_STRIP_STATUS_MODE
#endif

#if defined(USE_MAX7456) || defined(USE_FRSKYOSD) || defined(USE_MSP_DISPLAYPORT)
#ifndef USE_VIDEO_SYSTEM
#define USE_VIDEO_SYSTEM
#endif
#endif

#if defined(USE_LED_STRIP) && !defined(USE_LED_STRIP_STATUS_MODE)
#define USE_WS2811_SINGLE_COLOUR
#endif

#if !defined(ENABLE_SIMULATOR_MULTITHREAD)
#define ENABLE_SIMULATOR_MULTITHREAD 0
#endif
#if !defined(ENABLE_SIMULATOR_IMU_SYNC)
#define ENABLE_SIMULATOR_IMU_SYNC 0
#endif
#if !defined(ENABLE_SIMULATOR_GYROPID_SYNC)
#define ENABLE_SIMULATOR_GYROPID_SYNC 0
#endif

#ifndef USE_CMS
#undef USE_CMS_FAILSAFE_MENU
#endif

#ifndef USE_DSHOT
#undef USE_DSHOT_TELEMETRY
#undef USE_DSHOT_BITBANG
#endif

#ifndef ENABLE_DYNAMIC_DSHOT_TELEMETRY
#define ENABLE_DYNAMIC_DSHOT_TELEMETRY 0
#endif

#ifndef USE_DSHOT_TELEMETRY
#undef USE_RPM_FILTER
#undef USE_DSHOT_TELEMETRY_STATS
#undef USE_DYN_IDLE
#endif

#if !defined(USE_BOARD_INFO)
#undef USE_SIGNATURE
#endif

#if !defined(USE_ACC)
#undef USE_GPS_RESCUE
#undef USE_ACRO_TRAINER
#endif

#if (!defined(USE_GPS_RESCUE) || !defined(USE_CMS_FAILSAFE_MENU))
#undef USE_CMS_GPS_RESCUE_MENU
#endif

#ifndef USE_BEEPER
#undef BEEPER_PIN
#undef BEEPER_PWM_HZ
#endif

#if defined(USE_DMA_SPEC)
#define USE_TIMER_DMA
#else
#undef USE_TIMER_MGMT
#endif

#if defined(USE_TIMER_MGMT)
#undef USED_TIMERS
#endif

// Hardware cross-deps: OF drivers need their rangefinder driver counterparts
// (the optical flow code lives inside the rangefinder driver files)
#if defined(USE_OPTICALFLOW_MT)
#ifndef USE_RANGEFINDER_MT
#define USE_RANGEFINDER_MT
#endif
#endif // USE_OPTICALFLOW_MT

#if defined(USE_OPTICALFLOW_UPT1)
#ifndef USE_RANGEFINDER_UPT1
#define USE_RANGEFINDER_UPT1
#endif
#endif // USE_OPTICALFLOW_UPT1

#if defined(USE_OPTICALFLOW_PB04)
#ifndef USE_RANGEFINDER_PB04
#define USE_RANGEFINDER_PB04
#endif
#endif // USE_OPTICALFLOW_PB04

// Bottom-up: individual rangefinder drivers → USE_RANGEFINDER
#if defined(USE_RANGEFINDER_HCSR04) || defined(USE_RANGEFINDER_TF) || defined(USE_RANGEFINDER_MT) || defined(USE_RANGEFINDER_NOOPLOOP) || defined(USE_RANGEFINDER_UPT1) || defined(USE_RANGEFINDER_PB04)
#ifndef USE_RANGEFINDER
#define USE_RANGEFINDER
#endif
#endif // USE_RANGEFINDER_XXX

// Bottom-up: individual opticalflow drivers → USE_OPTICALFLOW
#if defined(USE_OPTICALFLOW_MT) || defined(USE_OPTICALFLOW_UPT1) || defined(USE_OPTICALFLOW_PB04)
#ifndef USE_OPTICALFLOW
#define USE_OPTICALFLOW
#endif
#endif // USE_OPTICALFLOW_XXX

#if !defined(ENABLE_VIRTUAL_PITOT)
#define ENABLE_VIRTUAL_PITOT 0
#endif

// Bottom-up: individual pitot drivers → USE_PITOT
#if defined(USE_PITOT_MS4525) || ENABLE_VIRTUAL_PITOT
#ifndef USE_PITOT
#define USE_PITOT
#endif
#endif // USE_PITOT_XXX

#ifndef USE_GPS_RESCUE
#undef USE_CMS_GPS_RESCUE_MENU
#endif

#if defined(CONFIG_IN_RAM) || defined(CONFIG_IN_FILE) || defined(CONFIG_IN_EXTERNAL_FLASH) || defined(CONFIG_IN_SDCARD) || defined(CONFIG_IN_MEMORY_MAPPED_FLASH)
#ifndef EEPROM_SIZE
#define EEPROM_SIZE     4096
#endif
extern uint8_t eepromData[EEPROM_SIZE];
#define __config_start (*eepromData)
#define __config_end (*ARRAYEND(eepromData))
#else
#ifndef CONFIG_IN_FLASH
#define CONFIG_IN_FLASH
#endif
struct linker_symbol;
extern struct linker_symbol __config_start;   // configured via linker script when building binaries.
extern struct linker_symbol __config_end;
#ifdef FONTDATA_IN_FLASH
extern struct linker_symbol __fontdata_start; // configured via linker script when building binaries.
extern struct linker_symbol __fontdata_end;
#endif
#endif

#if defined(USE_RX_EXPRESSLRS)
// ELRS depends on CRSF telemetry
#if !defined(USE_TELEMETRY)
#define USE_TELEMETRY
#endif
#if !defined(USE_TELEMETRY_CRSF)
#define USE_TELEMETRY_CRSF
#endif
#if !defined(USE_CRSF_LINK_STATISTICS)
#define USE_CRSF_LINK_STATISTICS
#endif
#if !defined(USE_SERIALRX_CRSF)
#define USE_SERIALRX_CRSF
#endif
#endif

#if defined(USE_RX_SPI) || defined(USE_SERIALRX_SRXL2) || defined(USE_SERIALRX_CRSF)
#define USE_RX_BIND
#endif

#ifndef USE_GPS
#undef USE_GPS_PLUS_CODES
#undef USE_GPS_LAP_TIMER
#endif

#ifdef USE_GPS_LAP_TIMER
#define USE_CMS_GPS_LAP_TIMER_MENU
#endif

// Enable PINIO by default if any PIN is defined
#if !defined(USE_PINIO) && (defined(PINIO1_BOX) || defined(PINIO2_BOX) || defined(PINIO3_BOX) || defined(PINIO4_BOX))
#define USE_PINIO
#endif

#ifdef USE_PINIO
#ifndef USE_PINIOBOX
#define USE_PINIOBOX
#endif
#ifndef USE_PIN_PULL_UP_DOWN
#define USE_PIN_PULL_UP_DOWN
#endif
#endif // USE_PINIO

// GPS secondary defines - here (not common_pre.h) because SITL defines
// USE_GPS in target.h which is included after common_pre.h. USE_GPS_RESCUE
// additionally requires USE_ACC to match the earlier "!USE_ACC undef"
// invariant; re-apply USE_CMS_GPS_RESCUE_MENU gating afterwards.
// Add USE_GPS_NMEA for targets that support NMEA protocol
// to be able to use it at flight time
#ifdef USE_GPS
#if !defined(USE_GPS_UBLOX)
#define USE_GPS_UBLOX
#endif
#if !defined(USE_GPS_RESCUE) && defined(USE_ACC)
#define USE_GPS_RESCUE
#endif
#endif // USE_GPS

// The flight plan and multirotor GPS rescue fly through the shared autopilot
// stack: altitude via alt hold, XY via the position-hold task. Derive both so a
// build (cloud or target) selecting GPS or the flight plan alone still gets a
// complete, flyable stack; without the position-hold task a rescue climbs and
// turns for home but never flies there. Placed after USE_GPS_RESCUE is derived.
#if defined(USE_FLIGHT_PLAN) || (defined(USE_GPS_RESCUE) && !defined(USE_WING))
#if !defined(USE_ALTITUDE_HOLD)
#define USE_ALTITUDE_HOLD
#endif
#if !defined(USE_POSITION_HOLD)
#define USE_POSITION_HOLD
#endif
#endif

#if (!defined(USE_GPS_RESCUE) || !defined(USE_CMS_FAILSAFE_MENU))
#undef USE_CMS_GPS_RESCUE_MENU
#endif

/*****************************************************

 Place any ENABLE_X_FEATURE=0 definitions here for those
 yet to be defined, and also for any backward compatibility
 with USE_ flags.

 e.g.

 #if !defined(ENABLE_X_FEATURE) && defined(USE_X_FEATURE)
 #define ENABLE_X_FEATURE 1
 #elif !defined(ENABLE_X_FEATURE)
 #define ENABLE_X_FEATURE 0
 #endif

******************************************************/

#if !defined(ENABLE_HX711) && defined(USE_HX711)
#define ENABLE_HX711 1
#elif !defined(ENABLE_HX711)
#define ENABLE_HX711 0
#endif
#if ENABLE_HX711 && defined(HOSTED_BUILD)
#error "HX711 needs GPIO and is not supported on hosted builds"
#endif

#if !defined(ENABLE_OVERCLOCK_336_MHZ)
#define ENABLE_OVERCLOCK_336_MHZ 0
#endif

#if !defined(ENABLE_SERIAL_SKIP_CHECK_TX)
#define ENABLE_SERIAL_SKIP_CHECK_TX 0
#endif

#if !defined(ENABLE_SDIO_INIT)
#define ENABLE_SDIO_INIT 0
#endif

#if !defined(ENABLE_SDIO_PIN_CONFIG)
#define ENABLE_SDIO_PIN_CONFIG 0
#endif

#if !defined(ENABLE_SDIO_EXTERNAL_DMA)
#define ENABLE_SDIO_EXTERNAL_DMA 0
#endif

#if !defined(ENABLE_LED_STRIP_INVERSION)
#define ENABLE_LED_STRIP_INVERSION 0
#endif

#if !defined(ENABLE_RTC6705_DYNAMIC_POWER_CTRL)
#define ENABLE_RTC6705_DYNAMIC_POWER_CTRL 0
#endif

// STM32C5: drive boot source from the BOOT0 pin rather than the BOOT0
// option bit. Default on so a BF crash never strands the board without
// DFU recovery — set this to 0 in config.h for boards that wire BOOT0
// to VDD/float, where forcing BOOT_SEL=1 would land in DFU on every boot.
#if !defined(ENABLE_BOOT0_PIN_SELECT)
#define ENABLE_BOOT0_PIN_SELECT 1
#endif

// "set" of a setting that is not in this build is a note, not an error
#if !defined(ENABLE_CLI_ABSENT_SETTINGS)
#define ENABLE_CLI_ABSENT_SETTINGS 1
#endif

#if defined(USE_OSD_CUSTOM_TEXT) && !defined(ENABLE_OSD_CUSTOM_TEXT)
#define ENABLE_OSD_CUSTOM_TEXT 1
#elif !defined(ENABLE_OSD_CUSTOM_TEXT)
#define ENABLE_OSD_CUSTOM_TEXT 0
#endif

#if defined(USE_FLIGHT_PLAN) && !defined(ENABLE_FLIGHT_PLAN)
#define ENABLE_FLIGHT_PLAN 1
#elif !defined(ENABLE_FLIGHT_PLAN)
#define ENABLE_FLIGHT_PLAN 0
#endif

// GPS rescue (both the BOXGPSRESCUE switch and the failsafe procedure) flown as
// a synthesised flight-plan mission through the unified autopilot, instead of
// the legacy gps_rescue controller. Default-on wherever the flight-plan engine
// is available; multirotor targets without it (or flash-constrained) fall back
// to the legacy rescue controller, and a wing without it has no rescue.
#if !defined(ENABLE_RESCUE_PLAN)
#if ENABLE_FLIGHT_PLAN && defined(USE_GPS_RESCUE)
#define ENABLE_RESCUE_PLAN 1
#else
#define ENABLE_RESCUE_PLAN 0
#endif
#endif
#if ENABLE_RESCUE_PLAN && !(ENABLE_FLIGHT_PLAN && defined(USE_GPS_RESCUE))
#error "ENABLE_RESCUE_PLAN requires ENABLE_FLIGHT_PLAN and USE_GPS_RESCUE"
#endif
#if defined(USE_WING) && !ENABLE_RESCUE_PLAN
#undef USE_CMS_GPS_RESCUE_MENU
#endif

// Flight-plan OSD minimap: draws the stored mission, home and the flown trail
// as a character-cell map. Follows the flight-plan executor's multirotor-only
// gate and additionally needs an OSD and GPS. Derived here so every consumer
// (pg, osd, cli, core) shares one gate.
#if ENABLE_FLIGHT_PLAN && !defined(USE_WING) && defined(USE_OSD) && defined(USE_GPS)
#define USE_OSD_NAV_MAP
#endif

// Peer radar (FormationFlight / INAV-Radar over MSP) positions peers relative to
// our own GPS fix and only shows them on the OSD, so it needs GPS and OSD.
// USE_RADAR selects it: the cloud build option, or the TARGET_FLASH_SIZE >= 1024 block
// of common_pre.h for generic and board-config builds. ENABLE_RADAR=0 removes it.
#if !defined(ENABLE_RADAR)
#if defined(USE_RADAR) && defined(USE_GPS) && defined(USE_OSD)
#define ENABLE_RADAR 1
#else
#define ENABLE_RADAR 0
#endif
#elif ENABLE_RADAR && !(defined(USE_GPS) && defined(USE_OSD))
#error "ENABLE_RADAR requires USE_GPS and USE_OSD"
#endif
// The code tests ENABLE_RADAR only. USE_RADAR stays as the build option name that the
// generated msp_build_info.c tests, so keep it equal to ENABLE_RADAR. Then the build
// options that the firmware reports agree with the code that it contains.
#if ENABLE_RADAR && !defined(USE_RADAR)
#define USE_RADAR
#elif !ENABLE_RADAR
#undef USE_RADAR
#endif

#if defined(USE_POSITION_HOLD) && !(defined(USE_GPS) || defined(USE_OPTICALFLOW))
#error "USE_POSITION_HOLD requires USE_GPS and/or USE_OPTICALFLOW to be defined"
#endif

#if !defined(ENABLE_TELEMETRY_MAVLINK_MISSION)
#if defined(USE_TELEMETRY_MAVLINK) && ENABLE_FLIGHT_PLAN
#define ENABLE_TELEMETRY_MAVLINK_MISSION 1
#else
#define ENABLE_TELEMETRY_MAVLINK_MISSION 0
#endif
#endif

// The MAVLink library's mavlink_helpers.h includes <stdio.h>, which has to be
// seen before platform.h poisons sprintf/snprintf.
#if (defined(USE_SERIALRX_MAVLINK) || defined(USE_TELEMETRY_MAVLINK)) && !defined(ENABLE_STDIO_PREINCLUDE)
#define ENABLE_STDIO_PREINCLUDE
#endif

// MAVLink inbound COMMAND_LONG / COMMAND_INT actuation (arm/disarm, mode set,
// RTL, set-home, reboot). Defaults on wherever MAVLink telemetry is built in.
#if !defined(ENABLE_TELEMETRY_MAVLINK_COMMANDS)
#if defined(USE_TELEMETRY_MAVLINK)
#define ENABLE_TELEMETRY_MAVLINK_COMMANDS 1
#else
#define ENABLE_TELEMETRY_MAVLINK_COMMANDS 0
#endif
#endif

#if !defined(ENABLE_TELEMETRY_MAVLINK_PARAM)
#if defined(USE_TELEMETRY_MAVLINK)
#define ENABLE_TELEMETRY_MAVLINK_PARAM 1
#else
#define ENABLE_TELEMETRY_MAVLINK_PARAM 0
#endif
#endif

// Remote arming over MAVLink is opt-in at compile time for safety. The disarm
// path is always compiled in when commands are enabled; only the arm path is
// gated. When enabled, arming still routes through tryArm() and honours every
// arming-disable flag — there is no bypass.
#if !defined(ENABLE_REMOTE_ARM)
#define ENABLE_REMOTE_ARM 0
#endif

#if !defined(ENABLE_MSP_ARMING_DISABLE)
#define ENABLE_MSP_ARMING_DISABLE 1
#elif !ENABLE_MSP_ARMING_DISABLE && !defined(HOSTED_BUILD)
#error "ENABLE_MSP_ARMING_DISABLE 0 needs a hosted build"
#endif

// GCS-loss failsafe over MAVLink is opt-in at compile time.
#if !defined(ENABLE_MAVLINK_GCS_FAILSAFE) || !defined(USE_TELEMETRY_MAVLINK)
#undef ENABLE_MAVLINK_GCS_FAILSAFE
#define ENABLE_MAVLINK_GCS_FAILSAFE 0
#endif

#if defined(USE_MAVLINK_GCS_CONTROL) && !(defined(USE_SERIALRX_MAVLINK) && defined(USE_TELEMETRY_MAVLINK) && ENABLE_FLIGHT_PLAN)
#error "USE_MAVLINK_GCS_CONTROL needs MAVLink serial RX, MAVLink telemetry and the flight plan, which this target removes"
#endif

#if !defined(ENABLE_RX_UDP)
#define ENABLE_RX_UDP 0
#endif

#if !defined(ENABLE_CAN)
#define ENABLE_CAN 0
#endif

// DroneCAN is picked as a build option, the same way the flight plan is. The
// stack is meaningless without a CAN peripheral to drive, so the option is
// dropped rather than honoured on a platform that has none. Dropping it, rather
// than just ignoring it, keeps the build info honest: it reports on
// `#ifdef USE_DRONECAN`, and leaving it set would advertise a stack that was
// never compiled. The runtime PG flag (dronecan_enabled) still decides whether
// the task is started.
// The ESC protocol is its own build option, and it speaks over the stack, so
// picking it brings the stack with it.
#if defined(USE_DRONECAN_ESC) && !defined(USE_DRONECAN)
#define USE_DRONECAN
#endif

#if defined(USE_DRONECAN) && !ENABLE_CAN
#undef USE_DRONECAN
#undef USE_DRONECAN_ESC
#endif

#if defined(USE_DRONECAN) && !defined(ENABLE_DRONECAN)
#define ENABLE_DRONECAN 1
#elif !defined(ENABLE_DRONECAN)
#define ENABLE_DRONECAN 0
#endif

// DroneCAN ESC: command ESCs over CAN (uavcan.equipment.esc.RawCommand) and
// ingest their telemetry (uavcan.equipment.esc.Status), gated at runtime by
// selecting the DRONECAN motor protocol.
#if defined(USE_DRONECAN_ESC) && !defined(ENABLE_DRONECAN_ESC)
#define ENABLE_DRONECAN_ESC 1
#elif !defined(ENABLE_DRONECAN_ESC)
#define ENABLE_DRONECAN_ESC 0
#endif

// DroneCAN dynamic node-ID allocation: the FC acts as the centralised allocator,
// handing node IDs to unconfigured peers (e.g. ESCs). Runtime PG flag
// (dronecan_dna_enabled) decides whether the allocator actually runs.
#if !defined(ENABLE_DRONECAN_DNA)
#define ENABLE_DRONECAN_DNA ENABLE_DRONECAN
#endif

// First-cut probe for SPA06-003 (Goertek) over STM32C5 I3C1 in legacy-I2C
// mode. When set, the probe runs once after baroInit() to confirm I3C bring-up
// on PC10/PC11 by reading the SPA06 CHIP_ID (reg 0x0D) at address 0x77/0x76.
// Result lives in `spa06ProbeChipId` / `spa06ProbeStatus` (SWD-readable). Off
// by default; opt in from the board config.
#if !defined(ENABLE_BARO_SPA06_PROBE)
#define ENABLE_BARO_SPA06_PROBE 0
#endif

// LCD console — runtime debug terminal that scrolls printf/trace output to
// an attached LCD. Independent of the OSD/displayPort stack. Off by default;
// configs opt in by setting ENABLE_LCD_CONSOLE 1 plus a panel selector
// (LCD_CONSOLE_PANEL_STUB / _LTDC / _SSD1306_I2C / _ST7789_SPI / ...).
// ENABLE_LCD_PRINTF_REDIRECT routes the global tfp_printf sink to the LCD
// at boot; turn it off to keep the LCD reachable only via lcdConsolePrintf().
#if !defined(ENABLE_LCD_CONSOLE)
#define ENABLE_LCD_CONSOLE 0
#endif
#if !defined(ENABLE_LCD_PRINTF_REDIRECT)
#define ENABLE_LCD_PRINTF_REDIRECT ENABLE_LCD_CONSOLE
#endif

// Bench debug CLI primitives `dxr` (read) and `dxw` (write) for poking
// arbitrary 32-bit memory addresses from a connected terminal. Off by
// default; configs opt in for hardware bring-up by setting
// ENABLE_DEBUG_CLI_COMMANDS 1.
#if !defined(ENABLE_DEBUG_CLI_COMMANDS)
#define ENABLE_DEBUG_CLI_COMMANDS 0
#endif

// Open Bootloader contract — defaulted off; N6 target.h opts in.
// Defines BF_OBL_IWDG_REFRESH used to keep OBL's IWDG happy.
#if !defined(ENABLE_BF_OBL)
#define ENABLE_BF_OBL 0
#endif

#if ENABLE_BF_OBL
#include "platform/bf_obl_contract.h"
#endif

// Walk every GPIO pin not claimed by a peripheral and put it in a
// known-safe state at boot. Opted out on platforms whose IO layer
// can't yet skip restricted (e.g. RIFSC-protected) ports cleanly.
#if !defined(ENABLE_UNUSED_PINS_INIT)
#define ENABLE_UNUSED_PINS_INIT 1
#endif

#if !defined(ENABLE_OSD_CANVAS_SIZE_DEBUG) && (defined(OSD_CANVAS_SIZE_DEBUG) || defined(USE_OSD_CANVAS_SIZE_DEBUG))
#define ENABLE_OSD_CANVAS_SIZE_DEBUG 1
#elif !defined(ENABLE_OSD_CANVAS_SIZE_DEBUG)
#define ENABLE_OSD_CANVAS_SIZE_DEBUG 0
#endif
