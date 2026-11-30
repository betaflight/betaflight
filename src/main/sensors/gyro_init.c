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

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>

#include "platform.h"

#include "build/debug.h"

#include "common/axis.h"
#include "common/maths.h"
#include "common/filter.h"

#include "config/config.h"

#include "drivers/accgyro/accgyro.h"
#include "drivers/accgyro/accgyro_virtual.h"
#include "drivers/accgyro/accgyro_mpu.h"

#include "drivers/accgyro/accgyro_mpu6050.h"
#include "drivers/accgyro/accgyro_mpu6500.h"

#include "drivers/accgyro/accgyro_spi_bmi160.h"
#include "drivers/accgyro/accgyro_spi_bmi270.h"
#include "drivers/accgyro/accgyro_spi_bmi423.h"
#include "drivers/accgyro/accgyro_spi_bmi088.h"

#include "drivers/accgyro/accgyro_spi_icm20649.h"
#include "drivers/accgyro/accgyro_spi_icm20689.h"
#include "drivers/accgyro/accgyro_spi_icm426xx.h"
#include "drivers/accgyro/accgyro_spi_icm456xx.h"
#include "drivers/accgyro/accgyro_spi_icm56686.h"
#include "drivers/accgyro/accgyro_spi_icm40609.h"

#include "drivers/accgyro/accgyro_spi_l3gd20.h"
#include "drivers/accgyro/accgyro_spi_lsm6dso.h"
#include "drivers/accgyro/accgyro_spi_lsm6dsv16x.h"

#include "drivers/accgyro/accgyro_spi_mpu6000.h"
#include "drivers/accgyro/accgyro_spi_mpu6500.h"
#include "drivers/accgyro/accgyro_spi_mpu9250.h"

#include "drivers/accgyro/gyro_sync.h"

#include "fc/runtime_config.h"

#ifdef USE_DYN_NOTCH_FILTER
#include "flight/dyn_notch_filter.h"
#endif

#ifdef USE_RPM_FILTER
#include "flight/rpm_filter.h"
#endif

#include "pg/gyrodev.h"

#include "sensors/gyro.h"
#include "sensors/sensors.h"

#include "gyro_init.h"

// The gyro buffer is split 50/50, the first half for the transmit buffer, the second half for the receive buffer
// This buffer is large enough for the gyros currently supported in accgyro_mpu.c but should be reviewed id other
// gyro types are supported with SPI DMA.
#define GYRO_BUF_SIZE 32

static uint8_t gyroDetectedFlags = 0;

static uint16_t calculateNyquistAdjustedNotchHz(uint16_t notchHz, uint16_t notchCutoffHz)
{
    // Limit the nyquist to 95% to help with stability
    const uint32_t gyroFrequencyNyquist = (1000000 / 2 / gyro.targetLooptime) * 0.95f;
    if (notchHz > gyroFrequencyNyquist) {
        if (notchCutoffHz < gyroFrequencyNyquist) {
            notchHz = gyroFrequencyNyquist;
        } else {
            notchHz = 0;
        }
    }

    return notchHz;
}

static void gyroInitFilterNotch1(uint16_t notchHz, uint16_t notchCutoffHz)
{
    gyro.notchFilter1ApplyFn = nullFilterApply;

    notchHz = calculateNyquistAdjustedNotchHz(notchHz, notchCutoffHz);

    if (notchHz != 0 && notchCutoffHz != 0) {
        gyro.notchFilter1ApplyFn = (filterApplyFnPtr)svfNotchApply;
        const float notchQ = filterGetNotchQ(notchHz, notchCutoffHz);
        for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
            svfNotchInit(&gyro.notchFilter1[axis], notchHz, gyro.targetLooptime * 1e-6f, notchQ);
        }
    }
}

static void gyroInitFilterNotch2(uint16_t notchHz, uint16_t notchCutoffHz)
{
    gyro.notchFilter2ApplyFn = nullFilterApply;

    notchHz = calculateNyquistAdjustedNotchHz(notchHz, notchCutoffHz);

    if (notchHz != 0 && notchCutoffHz != 0) {
        gyro.notchFilter2ApplyFn = (filterApplyFnPtr)svfNotchApply;
        const float notchQ = filterGetNotchQ(notchHz, notchCutoffHz);
        for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
            svfNotchInit(&gyro.notchFilter2[axis], notchHz, gyro.targetLooptime * 1e-6f, notchQ);
        }
    }
}

static bool gyroInitLowpassFilterLpf(int slot, int type, uint16_t lpfHz, uint32_t looptime)
{
    filterApplyFnPtr *lowpassFilterApplyFn;
    gyroLowpassFilter_t *lowpassFilter = NULL;

    switch (slot) {
    case FILTER_LPF1:
        lowpassFilterApplyFn = &gyro.lowpassFilterApplyFn;
        lowpassFilter = gyro.lowpassFilter;
        break;

    case FILTER_LPF2:
        lowpassFilterApplyFn = &gyro.lowpass2FilterApplyFn;
        lowpassFilter = gyro.lowpass2Filter;
        break;

    default:
        return false;
    }

    bool ret = false;

    // Limit the nyquist to 95% to help with stability
    const uint32_t gyroFrequencyNyquist = (1000000 / 2 / looptime) * 0.95f;
    const float gyroDt = looptime * 1e-6f;

    // Dereference the pointer to null before checking valid cutoff and filter
    // type. It will be overridden for positive cases.
    *lowpassFilterApplyFn = nullFilterApply;

    // If lowpass cutoff has been specified
    if (lpfHz) {
        switch (type) {
        case FILTER_PT1:
            *lowpassFilterApplyFn = (filterApplyFnPtr) pt1FilterApply;
            for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
                pt1FilterInit(&lowpassFilter[axis].pt1FilterState, pt1FilterGain(lpfHz, gyroDt));
            }
            ret = true;
            break;
        case FILTER_SVF:
            if (lpfHz <= gyroFrequencyNyquist) {
                *lowpassFilterApplyFn = (filterApplyFnPtr) svfLowpassFilterApply;
                for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
                    svfLowpassFilterInit(&lowpassFilter[axis].svfLowpassFilterState, lpfHz, gyroDt);
                }
                ret = true;
            }
            break;
        case FILTER_PT2:
            *lowpassFilterApplyFn = (filterApplyFnPtr) pt2FilterApply;
            for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
                pt2FilterInit(&lowpassFilter[axis].pt2FilterState, pt2FilterGain(lpfHz, gyroDt));
            }
            ret = true;
            break;
        case FILTER_PT3:
            *lowpassFilterApplyFn = (filterApplyFnPtr) pt3FilterApply;
            for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
                pt3FilterInit(&lowpassFilter[axis].pt3FilterState, pt3FilterGain(lpfHz, gyroDt));
            }
            ret = true;
            break;
        }
    }
    return ret;
}

#ifdef USE_DYN_LPF
static void dynLpfFilterInit(void)
{
    if (gyroConfig()->gyro_lpf1_dyn_min_hz > 0) {
        switch (gyroConfig()->gyro_lpf1_type) {
        case FILTER_PT1:
            gyro.dynLpfFilter = DYN_LPF_PT1;
            break;
        case FILTER_SVF:
            gyro.dynLpfFilter = DYN_LPF_SVF;
            break;
        case FILTER_PT2:
            gyro.dynLpfFilter = DYN_LPF_PT2;
            break;
        case FILTER_PT3:
            gyro.dynLpfFilter = DYN_LPF_PT3;
            break;
        default:
            gyro.dynLpfFilter = DYN_LPF_NONE;
            break;
        }
    } else {
        gyro.dynLpfFilter = DYN_LPF_NONE;
    }
    gyro.dynLpfMin = gyroConfig()->gyro_lpf1_dyn_min_hz;
    gyro.dynLpfMax = gyroConfig()->gyro_lpf1_dyn_max_hz;
    gyro.dynLpfCurveExpo = gyroConfig()->gyro_lpf1_dyn_expo;
}
#endif

void gyroInitFilters(void)
{
    uint16_t gyro_lpf1_init_hz = gyroConfig()->gyro_lpf1_static_hz;

#ifdef USE_DYN_LPF
    if (gyroConfig()->gyro_lpf1_dyn_min_hz > 0) {
        gyro_lpf1_init_hz = gyroConfig()->gyro_lpf1_dyn_min_hz;
    }
#endif

    gyroInitLowpassFilterLpf(
      FILTER_LPF1,
      gyroConfig()->gyro_lpf1_type,
      gyro_lpf1_init_hz,
      gyro.targetLooptime
    );

    gyro.downsampleFilterEnabled = gyroInitLowpassFilterLpf(
      FILTER_LPF2,
      gyroConfig()->gyro_lpf2_type,
      gyroConfig()->gyro_lpf2_static_hz,
      gyro.sampleLooptime
    );

    gyroInitFilterNotch1(gyroConfig()->gyro_soft_notch_hz_1, gyroConfig()->gyro_soft_notch_cutoff_1);
    gyroInitFilterNotch2(gyroConfig()->gyro_soft_notch_hz_2, gyroConfig()->gyro_soft_notch_cutoff_2);
#ifdef USE_DYN_LPF
    dynLpfFilterInit();
#endif
#ifdef USE_DYN_NOTCH_FILTER
    dynNotchInit(dynNotchConfig(), gyro.targetLooptime);
#endif
#ifdef USE_RPM_FILTER
    rpmFilterInit(rpmFilterConfig(), gyro.targetLooptime);
#endif

    const float k = pt1FilterGain(GYRO_IMU_DOWNSAMPLE_CUTOFF_HZ, gyro.targetLooptime * 1e-6f);
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        pt1FilterInit(&gyro.imuGyroFilter[axis], k);
    }
}

#if defined(USE_GYRO_SLEW_LIMITER)
static void gyroInitSlewLimiter(gyroSensor_t *gyroSensor)
{

    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        gyroSensor->gyroDev.gyroADCRawPrevious[axis] = 0;
    }
}
#endif

static void gyroInitSensorFilters(gyroSensor_t *gyroSensor)
{
#if defined(USE_GYRO_SLEW_LIMITER)
    gyroInitSlewLimiter(gyroSensor);
#else
    UNUSED(gyroSensor);
#endif
}

void gyroInitSensor(gyroSensor_t *gyroSensor, const gyroDeviceConfig_t *config)
{
    gyroSensor->gyroDev.gyro_high_fsr = gyroConfig()->gyro_high_fsr;
    gyroSensor->gyroDev.gyroAlign = config->alignment;
    buildRotationMatrixFromAngles(&gyroSensor->gyroDev.rotationMatrix, &config->customAlignment);
    gyroSensor->gyroDev.mpuIntExtiTag = config->extiTag;
    gyroSensor->gyroDev.hardware_lpf = gyroConfig()->gyro_hardware_lpf;
    gyroSensor->gyroDev.accCsnTag = config->accCsnTag;
    gyroSensor->gyroDev.deviceIndex = config->index;
    gyroSensor->gyroDev.spiBus = config->spiBus;

    // The targetLooptime gets set later based on the active sensor's gyroSampleRateHz and pid_process_denom
#ifdef USE_VIRTUAL_GYRO
    if (gyroSensor->gyroDev.gyroHardware == GYRO_VIRTUAL) {
        gyroSensor->gyroDev.gyroSampleRateHz = VIRTUAL_GYRO_SAMPLE_RATE_HZ;
        gyroSensor->gyroDev.accSampleRateHz = VIRTUAL_GYRO_SAMPLE_RATE_HZ;
        gyroSensor->gyroDev.gyroRateKHz = GYRO_RATE_1_kHz;
    } else
#endif
    {
        gyroSensor->gyroDev.gyroSampleRateHz = gyroSetSampleRate(&gyroSensor->gyroDev);
    }
    gyroSensor->gyroDev.initFn(&gyroSensor->gyroDev);

    // As new gyros are supported, be sure to add them below based on whether they are subject to the overflow/inversion bug
    // Any gyro not explicitly defined will default to not having built-in overflow protection as a safe alternative.
    switch (gyroSensor->gyroDev.gyroHardware) {
    case GYRO_NONE:    // Won't ever actually get here, but included to account for all gyro types
    case GYRO_DEFAULT:
    case GYRO_VIRTUAL:
    case GYRO_MPU6050:
    case GYRO_L3GD20:
    case GYRO_BMI160:
    case GYRO_BMI270:
    case GYRO_BMI423:
    case GYRO_BMI088:
    case GYRO_MPU6000:
    case GYRO_MPU6500:
    case GYRO_MPU9250:
    case GYRO_LSM6DSO:
    case GYRO_LSM6DSV16X:
    case GYRO_LSM6DSV32X:
    case GYRO_LSM6DSK320X:
    case GYRO_ICM42622P:
    case GYRO_ICM42686P:
    case GYRO_ICM42688P:
    case GYRO_IIM42652:
    case GYRO_IIM42653:
    case GYRO_ICM42605:
    case GYRO_ICM45686:
    case GYRO_ICM45605:
    case GYRO_ICM56686:
        gyroSensor->gyroDev.gyroHasOverflowProtection = true;
        break;

    case GYRO_ICM20601:
    case GYRO_ICM20602:
    case GYRO_ICM20608G:
    case GYRO_ICM20649:  // we don't actually know if this is affected, but as there are currently no flight controllers using it we err on the side of caution
    case GYRO_ICM20689:
        gyroSensor->gyroDev.gyroHasOverflowProtection = false;
        break;

    default:
        gyroSensor->gyroDev.gyroHasOverflowProtection = false;  // default catch for newly added gyros until proven to be unaffected
        break;
    }

    gyroInitSensorFilters(gyroSensor);
}

STATIC_UNIT_TESTED gyroHardware_e gyroDetect(gyroDev_t *dev)
{
    gyroHardware_e gyroHardware = GYRO_DEFAULT;

    switch (gyroHardware) {
    case GYRO_DEFAULT:
        FALLTHROUGH;

#ifdef USE_GYRO_MPU6050
    case GYRO_MPU6050:
        if (mpu6050GyroDetect(dev)) {
            gyroHardware = GYRO_MPU6050;
            break;
        }
        FALLTHROUGH;
#endif

#ifdef USE_GYRO_L3GD20
    case GYRO_L3GD20:
        if (l3gd20GyroDetect(dev)) {
            gyroHardware = GYRO_L3GD20;
            break;
        }
        FALLTHROUGH;
#endif

#ifdef USE_GYRO_SPI_MPU6000
    case GYRO_MPU6000:
        if (mpu6000SpiGyroDetect(dev)) {
            gyroHardware = GYRO_MPU6000;
            break;
        }
        FALLTHROUGH;
#endif

#if defined(USE_GYRO_MPU6500) || defined(USE_GYRO_SPI_MPU6500)
    case GYRO_MPU6500:
    case GYRO_ICM20601:
    case GYRO_ICM20602:
    case GYRO_ICM20608G:
#ifdef USE_GYRO_SPI_MPU6500
        if (mpu6500SpiGyroDetect(dev)) {
#else
        if (mpu6500GyroDetect(dev)) {
#endif
            switch (dev->mpuDetectionResult.sensor) {
            case MPU_9250_SPI:
                gyroHardware = GYRO_MPU9250;
                break;
            case ICM_20601_SPI:
                gyroHardware = GYRO_ICM20601;
                break;
            case ICM_20602_SPI:
                gyroHardware = GYRO_ICM20602;
                break;
            case ICM_20608_SPI:
                gyroHardware = GYRO_ICM20608G;
                break;
            default:
                gyroHardware = GYRO_MPU6500;
            }
            break;
        }
        FALLTHROUGH;
#endif

#ifdef USE_GYRO_SPI_MPU9250
    case GYRO_MPU9250:
        if (mpu9250SpiGyroDetect(dev)) {
            gyroHardware = GYRO_MPU9250;
            break;
        }
        FALLTHROUGH;
#endif

#ifdef USE_GYRO_SPI_ICM20649
    case GYRO_ICM20649:
        if (icm20649SpiGyroDetect(dev)) {
            gyroHardware = GYRO_ICM20649;
            break;
        }
        FALLTHROUGH;
#endif

#ifdef USE_GYRO_SPI_ICM20689
    case GYRO_ICM20689:
        if (icm20689SpiGyroDetect(dev)) {
            gyroHardware = GYRO_ICM20689;
            break;
        }
        FALLTHROUGH;
#endif

#if defined(USE_GYRO_SPI_ICM42605) || defined(USE_ACCGYRO_ICM42622P) || defined(USE_ACCGYRO_ICM42686P) || defined(USE_GYRO_SPI_ICM42688P) || defined(USE_ACCGYRO_IIM42652) || defined(USE_ACCGYRO_IIM42653)
    case GYRO_ICM42605:
    case GYRO_ICM42622P:
    case GYRO_ICM42688P:
    case GYRO_ICM42686P:
    case GYRO_IIM42652:
    case GYRO_IIM42653:
        if (icm426xxSpiGyroDetect(dev)) {
            switch (dev->mpuDetectionResult.sensor) {
            case ICM_42605_SPI:
                gyroHardware = GYRO_ICM42605;
                break;
            case ICM_42622P_SPI:
                gyroHardware = GYRO_ICM42622P;
                break;
            case ICM_42688P_SPI:
                gyroHardware = GYRO_ICM42688P;
                break;
            case ICM_42686P_SPI:
                gyroHardware = GYRO_ICM42686P;
                break;
            case IIM_42652_SPI:
                gyroHardware = GYRO_IIM42652;
                break;
            case IIM_42653_SPI:
                gyroHardware = GYRO_IIM42653;
                break;
            default:
                gyroHardware = GYRO_NONE;
                break;
            }
            break;
        }
        FALLTHROUGH;
#endif

#if defined(USE_ACCGYRO_ICM45686) || defined(USE_ACCGYRO_ICM45605)
    case GYRO_ICM45686:
    case GYRO_ICM45605:
        if (icm456xxSpiGyroDetect(dev)) {
            switch (dev->mpuDetectionResult.sensor) {
            case ICM_45686_SPI:
                gyroHardware = GYRO_ICM45686;
                break;
            case ICM_45605_SPI:
                gyroHardware = GYRO_ICM45605;
                break;
            default:
                gyroHardware = GYRO_NONE;
                break;
            }
            break;
        }
        FALLTHROUGH;
#endif

#if defined(USE_ACCGYRO_ICM56686)
    case GYRO_ICM56686:
        if (icm56686SpiGyroDetect(dev)) {
            gyroHardware = GYRO_ICM56686;
            break;
        }
        FALLTHROUGH;
#endif

#ifdef USE_ACCGYRO_BMI160
    case GYRO_BMI160:
        if (bmi160SpiGyroDetect(dev)) {
            gyroHardware = GYRO_BMI160;
            break;
        }
        FALLTHROUGH;
#endif

#ifdef USE_ACCGYRO_BMI270
    case GYRO_BMI270:
        if (bmi270SpiGyroDetect(dev)) {
            gyroHardware = GYRO_BMI270;
            break;
        }
        FALLTHROUGH;
#endif

#ifdef USE_ACCGYRO_BMI423
    case GYRO_BMI423:
        if (bmi423SpiGyroDetect(dev)) {
            gyroHardware = GYRO_BMI423;
            break;
        }
        FALLTHROUGH;
#endif

#ifdef USE_ACCGYRO_BMI088
    case GYRO_BMI088:
        if (bmi088SpiGyroDetect(dev)) {
            gyroHardware = GYRO_BMI088;
            break;
        }
        FALLTHROUGH;
#endif

#ifdef USE_ACCGYRO_LSM6DSO
    case GYRO_LSM6DSO:
        if (lsm6dsoSpiGyroDetect(dev)) {
            gyroHardware = GYRO_LSM6DSO;
            break;
        }
        FALLTHROUGH;
#endif

#if defined(USE_ACCGYRO_LSM6DSV16X) || defined(USE_ACCGYRO_LSM6DSV32X)
#ifdef USE_ACCGYRO_LSM6DSV16X
    case GYRO_LSM6DSV16X:
#endif
#ifdef USE_ACCGYRO_LSM6DSV32X
    case GYRO_LSM6DSV32X:
#endif
        if (lsm6dsv16xSpiGyroDetect(dev)) {
            gyroHardware = dev->mpuDetectionResult.sensor == LSM6DSV32X_SPI ? GYRO_LSM6DSV32X : GYRO_LSM6DSV16X;
            break;
        }
        FALLTHROUGH;
#endif

#ifdef USE_ACCGYRO_LSM6DSK320X
    case GYRO_LSM6DSK320X:
        if (lsm6dsk320xSpiGyroDetect(dev)) {
            gyroHardware = GYRO_LSM6DSK320X;
            break;
        }
        FALLTHROUGH;
#endif

#ifdef USE_ACCGYRO_ICM40609D
    case GYRO_ICM40609D:
        if (icm40609SpiGyroDetect(dev)) {
            gyroHardware = GYRO_ICM40609D;
            break;
        }
        FALLTHROUGH;
#endif

#ifdef USE_VIRTUAL_GYRO
    case GYRO_VIRTUAL:
        if (virtualGyroDetect(dev)) {
            gyroHardware = GYRO_VIRTUAL;
            break;
        }
        FALLTHROUGH;
#endif

    default:
        UNUSED(dev);
        gyroHardware = GYRO_NONE;
    }

    if (gyroHardware != GYRO_NONE) {
        sensorsSet(SENSOR_GYRO);
    }

    return gyroHardware;
}

static bool gyroDetectSensor(gyroSensor_t *gyroSensor, const gyroDeviceConfig_t *config)
{
#ifdef USE_VIRTUAL_GYRO
    UNUSED(config);
#else
    // BMI088's accelerometer is a separate SPI die. Preserve its companion
    // CS before gyro detection so a later accelerometer selection can use it.
    gyroSensor->gyroDev.accCsnTag = config->accCsnTag;
    gyroSensor->gyroDev.deviceIndex = config->index;
    gyroSensor->gyroDev.spiBus = config->spiBus;
    bool gyroFound = mpuDetect(&gyroSensor->gyroDev, config);
    if (!gyroFound) {
        return false;
    }
#endif

    const gyroHardware_e gyroHardware = gyroDetect(&gyroSensor->gyroDev);
    gyroSensor->gyroDev.gyroHardware = gyroHardware;

    return gyroHardware != GYRO_NONE;
}

static void gyroPreInitSensor(const gyroDeviceConfig_t *config)
{
#ifdef USE_VIRTUAL_GYRO
    UNUSED(config);
#else
    mpuPreInit(config);
#endif
}

void gyroPreInit(void)
{
    for (int i = 0; i < GYRO_COUNT; i++) {
        gyroPreInitSensor(gyroDeviceConfig(i));
    }
}

bool gyroInit(void)
{
#ifdef USE_GYRO_OVERFLOW_CHECK
    if (gyroConfig()->checkOverflow == GYRO_OVERFLOW_CHECK_YAW) {
        gyro.overflowAxisMask = GYRO_OVERFLOW_Z;
    } else if (gyroConfig()->checkOverflow == GYRO_OVERFLOW_CHECK_ALL_AXES) {
        gyro.overflowAxisMask = GYRO_OVERFLOW_X | GYRO_OVERFLOW_Y | GYRO_OVERFLOW_Z;
    } else {
        gyro.overflowAxisMask = 0;
    }
#endif

    gyro.gyroDebugMode = DEBUG_NONE;
    gyro.useMultiGyroDebugging = false;
    gyro.gyroHasOverflowProtection = true;

    switch (debugMode) {
    case DEBUG_FFT:
    case DEBUG_FFT_FREQ:
    case DEBUG_GYRO_RAW:
    case DEBUG_GYRO_FILTERED:
    case DEBUG_DYN_LPF:
    case DEBUG_GYRO_SAMPLE:
        gyro.gyroDebugMode = debugMode;
        break;
    case DEBUG_MULTI_GYRO_DIFF:
    case DEBUG_MULTI_GYRO_RAW:
    case DEBUG_MULTI_GYRO_SCALED:
        gyro.useMultiGyroDebugging = true;
        break;
    }

    gyroDetectedFlags = 0;
    uint8_t gyrosToScan = gyroConfig()->gyrosDetected;
    // scan all gyros if gyrosDetected is zero
    if (gyrosToScan == 0) {
        gyrosToScan = 0xff;
    }
    // always scan gyro_enabled_bitmask
    gyrosToScan |= gyroConfig()->gyro_enabled_bitmask;

    // Ensure we scan all configured gyros on boards with multiple gyros
    // This fixes the issue where if the first gyro was previously detected but is now missing,
    // we still attempt to detect other gyros that may be present
    for (int i = 0; i < GYRO_COUNT; i++) {
        if (gyroDeviceConfig(i)->busType != BUS_TYPE_NONE) {
            gyrosToScan |= GYRO_MASK(i);
        }
    }

    gyro.gyroDebugAxis = gyroConfig()->gyro_filter_debug_axis;

    for (int i = 0; i < GYRO_COUNT; i++) {
        detectedGyros[i] = GYRO_NONE;
        // Only attempt to detect a gyro if it's enabled or we're doing an auto-scan
        if (gyrosToScan & GYRO_MASK(i)) {
            if (gyroDetectSensor(&gyro.gyroSensor[i], gyroDeviceConfig(i))) {
                // If we detected a gyro, make sure it's in the enabled bitmask
                // This ensures that during first boot, all detected gyros are enabled
                gyroDetectedFlags |= GYRO_MASK(i);
                detectedGyros[i] = gyro.gyroSensor[i].gyroDev.gyroHardware;
            }
        }
    }

    if (gyroDetectedFlags == 0) {
        // No gyros detected at all - this is a critical failure
        // Set minimal safe defaults to prevent lockups
        gyro.sampleRateHz = 1000;  // Safe default to prevent division by zero
        gyro.accSampleRateHz = 1000;
        gyro.scale = 1.0f;
        gyro.rawSensorDev = NULL;
        detectedSensors[SENSOR_INDEX_GYRO] = GYRO_NONE;
        return false;
    }

    bool eepromWriteRequired = false;
    if (gyrosToScan != gyroConfigMutable()->gyrosDetected) {
        gyroConfigMutable()->gyrosDetected = gyroDetectedFlags;
        eepromWriteRequired = true;
    }

    // check if all enabled sensors are detected
    gyro.gyroEnabledBitmask = gyroDetectedFlags & gyroConfig()->gyro_enabled_bitmask;

    // If no gyros are enabled but some are detected, enable at least the first detected gyro
    // This prevents lockups when configuration is inconsistent
    if (gyro.gyroEnabledBitmask == 0 && gyroDetectedFlags != 0) {
        gyro.gyroEnabledBitmask = gyroDetectedFlags & -gyroDetectedFlags;
    }

    // gyro drivers read rxBuf as int16_t, so keep each buffer at least 16-bit aligned
    // (DMA_DATA is empty on some platforms; GYRO_BUF_SIZE / 2 is even, so every sub-buffer stays aligned)
    static DMA_DATA uint8_t gyroBuf[GYRO_COUNT][2][GYRO_BUF_SIZE / 2] __attribute__((aligned(4)));

    for (int i = 0; i < GYRO_COUNT; i++) {
        if (gyroDetectedFlags & GYRO_MASK(i)) {  // Only initialize detected gyros
            // SPI DMA buffer required per device
            gyro.gyroSensor[i].gyroDev.dev.txBuf = gyroBuf[i][0];
            gyro.gyroSensor[i].gyroDev.dev.rxBuf = gyroBuf[i][1];

            gyroInitSensor(&gyro.gyroSensor[i], gyroDeviceConfig(i));
        }
    }

    // Initialization establishes the sample rate and scale, including variants
    // sharing a hardware type. Only combine gyros with matching values.
    bool gyro_hardware_compatible = true;
    uint16_t gyro_sample_rate = 0;
    float gyro_scale = 0.0f;
    bool firstFound = false;
    for (int i = 0; i < GYRO_COUNT; i++) {
        if (gyro.gyroEnabledBitmask & GYRO_MASK(i)) {
            if (!firstFound) {
                firstFound = true;
                gyro_sample_rate = gyro.gyroSensor[i].gyroDev.gyroSampleRateHz;
                gyro_scale = gyro.gyroSensor[i].gyroDev.scale;
            } else if ((gyro_sample_rate != gyro.gyroSensor[i].gyroDev.gyroSampleRateHz) ||
                       (gyro_scale != gyro.gyroSensor[i].gyroDev.scale)) {
                gyro_hardware_compatible = false;
            }
        }
    }

    if (!gyro_hardware_compatible) {
        // If the enabled IMUs are incompatible, use only the first enabled IMU.
        gyro.gyroEnabledBitmask = gyro.gyroEnabledBitmask & -gyro.gyroEnabledBitmask;
    }

    if (gyroConfigMutable()->gyro_enabled_bitmask != gyro.gyroEnabledBitmask) {
        gyroConfigMutable()->gyro_enabled_bitmask = gyro.gyroEnabledBitmask;
        eepromWriteRequired = true;
    }

    for (int i = 0; i < GYRO_COUNT; i++) {
        if (gyro.gyroEnabledBitmask & GYRO_MASK(i)) {
            gyro.gyroHasOverflowProtection = gyro.gyroHasOverflowProtection
                                             && gyro.gyroSensor[i].gyroDev.gyroHasOverflowProtection;
        }
    }

    if (eepromWriteRequired) {
        writeEEPROM();
    }

    // Use the first enabled gyro for our scale and raw sensor dev
    int firstGyro = firstEnabledGyro();
    if (firstGyro >= 0) {
        detectedSensors[SENSOR_INDEX_GYRO] = gyro.gyroSensor[firstGyro].gyroDev.gyroHardware;
        gyro.scale = gyro.gyroSensor[firstGyro].gyroDev.scale;
        gyro.rawSensorDev = &gyro.gyroSensor[firstGyro].gyroDev;
    } else {
        // no gyros enabled
        detectedSensors[SENSOR_INDEX_GYRO] = GYRO_NONE;
        gyro.scale = 1.0f;
        gyro.rawSensorDev = NULL;
    }

    if (gyro.rawSensorDev) {
        gyro.sampleRateHz = gyro.rawSensorDev->gyroSampleRateHz;
        gyro.accSampleRateHz = gyro.rawSensorDev->accSampleRateHz;
    } else {
        gyro.sampleRateHz = 0;
        gyro.accSampleRateHz = 0;
    }

    return true;
}

uint8_t getGyroDetectedFlags(void)
{
    return gyroDetectedFlags;
}

void gyroSetTargetLooptime(uint8_t pidDenom)
{
    activePidLoopDenom = pidDenom;
    if (gyro.sampleRateHz) {
        gyro.sampleLooptime = 1e6f / gyro.sampleRateHz;
        gyro.targetLooptime = activePidLoopDenom * 1e6f / gyro.sampleRateHz;
    } else {
        gyro.sampleLooptime = 0;
        gyro.targetLooptime = 0;
    }
}

gyroDev_t *gyroActiveDev(void)
{
    return gyro.rawSensorDev;
}

const mpuDetectionResult_t *gyroMpuDetectionResult(void)
{
    return &gyro.rawSensorDev->mpuDetectionResult;
}

int16_t gyroRateDps(int axis)
{
    return lrintf(gyro.gyroADCf[axis] / gyro.rawSensorDev->scale);
}

#ifdef USE_GYRO_REGISTER_DUMP
static extDevice_t *gyroExtDevice(uint8_t idx)
{
    return &gyro.gyroSensor[idx].gyroDev.dev;
}

uint8_t gyroReadRegister(uint8_t whichSensor, uint8_t reg)
{
    if (whichSensor < GYRO_COUNT) {
        return mpuGyroReadRegister(gyroExtDevice(whichSensor), reg);
    } else {
        return 0;
    }
}
#endif // USE_GYRO_REGISTER_DUMP

int firstEnabledGyro(void)
{
    if (gyro.gyroEnabledBitmask != 0) {
        return llog2(gyro.gyroEnabledBitmask & -gyro.gyroEnabledBitmask);
    } else {
        // no gyro is enabled
        return -1;
    }
}

STATIC_UNIT_TESTED int gyroFindSensorIndexByHardware(const gyroSensor_t *sensors, int count, gyroHardware_e hardware)
{
    for (int i = 0; i < count; i++) {
        if (sensors[i].gyroDev.gyroHardware == hardware) {
            return i;
        }
    }
    return -1;
}

gyroDev_t *gyroDevByHardware(gyroHardware_e hardware, int *index)
{
    const int found = gyroFindSensorIndexByHardware(gyro.gyroSensor, GYRO_COUNT, hardware);
    if (index) {
        *index = found;
    }
    return found >= 0 ? &gyro.gyroSensor[found].gyroDev : NULL;
}
