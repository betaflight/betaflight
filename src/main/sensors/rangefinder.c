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

#include "platform.h"

#ifdef USE_RANGEFINDER

#include "build/build_config.h"
#include "build/debug.h"

#include "common/maths.h"
#include "common/time.h"
#include "common/utils.h"

#include "config/config.h"
#include "config/feature.h"

#include "drivers/bus.h"
#include "drivers/bus_i2c_busdev.h"
#include "drivers/io.h"
#include "drivers/rangefinder/rangefinder.h"
#include "drivers/rangefinder/rangefinder_hcsr04.h"
#include "drivers/rangefinder/rangefinder_lidartf.h"
#include "drivers/rangefinder/rangefinder_lidarmt.h"
#include "drivers/rangefinder/rangefinder_nooploop.h"
#include "drivers/rangefinder/rangefinder_pb04.h"
#include "drivers/rangefinder/rangefinder_upt1.h"
#include "drivers/rangefinder/rangefinder_vl53l0x.h"
#include "drivers/time.h"

#include "fc/runtime_config.h"
#include "io/serial.h"

#include "pg/pg.h"
#include "pg/pg_ids.h"

#include "scheduler/scheduler.h"

#include "sensors/sensors.h"
#include "sensors/rangefinder.h"
#include "sensors/battery.h"


//#include "uav_interconnect/uav_interconnect.h"

// XXX Interface to CF/BF legacy(?) altitude estimation code.
// XXX Will be gone once iNav's estimator is ported.
int16_t rangefinderMaxRangeCm;
int16_t rangefinderMaxAltWithTiltCm;
int16_t rangefinderCfAltCm; // Complimentary Filter altitude

rangefinder_t rangefinder;

#define RANGEFINDER_HARDWARE_TIMEOUT_MS         500     // Accept 500ms of non-responsive sensor, report HW failure otherwise

#define RANGEFINDER_DYNAMIC_THRESHOLD           600     //Used to determine max. usable rangefinder disatance
#define RANGEFINDER_DYNAMIC_FACTOR              75

#ifndef DEFAULT_RANGEFINDER_I2C_ADDRESS
#define DEFAULT_RANGEFINDER_I2C_ADDRESS 0
#endif

PG_REGISTER_WITH_RESET_TEMPLATE(rangefinderConfig_t, rangefinderConfig, PG_RANGEFINDER_CONFIG, 1);

PG_RESET_TEMPLATE(rangefinderConfig_t, rangefinderConfig,
    .rangefinder_hardware = RANGEFINDER_NONE,
    .rangefinder_uart = SERIAL_PORT_NONE,
    .rangefinder_busType = BUS_TYPE_I2C,
    .rangefinder_i2c_device = I2C_DEV_TO_CFG(RANGEFINDER_I2C_INSTANCE),
    .rangefinder_i2c_address = DEFAULT_RANGEFINDER_I2C_ADDRESS,
);

#ifdef USE_RANGEFINDER_HCSR04
PG_REGISTER_WITH_RESET_TEMPLATE(sonarConfig_t, sonarConfig, PG_SONAR_CONFIG, 1);

PG_RESET_TEMPLATE(sonarConfig_t, sonarConfig,
    .triggerTag = IO_TAG(RANGEFINDER_HCSR04_TRIGGER_PIN),
    .echoTag = IO_TAG(RANGEFINDER_HCSR04_ECHO_PIN),
);
#endif

/*
 * Detect which rangefinder is present
 */
static bool rangefinderDetect(rangefinderDev_t * dev, uint8_t rangefinderHardwareToUse)
{
    rangefinderType_e rangefinderHardware = RANGEFINDER_NONE;

#if !defined(USE_RANGEFINDER_HCSR04) && !defined(USE_RANGEFINDER_TF) && !defined(USE_RANGEFINDER_NOOPLOOP) && !defined(USE_RANGEFINDER_UPT1) && !defined(USE_RANGEFINDER_VL53L0X)
    UNUSED(dev);
#endif

#ifdef USE_I2C
    // Only bus-attached rangefinders need an extDevice; serial/GPIO drivers must not be gated here.
    extDevice_t *extdev = &dev->dev;
    extdev->bus = NULL;
    bool busConfigured = false;
    switch (rangefinderConfig()->rangefinder_busType) {
        case BUS_TYPE_I2C:
            busConfigured = i2cBusSetInstance(extdev, rangefinderConfig()->rangefinder_i2c_device);
            if (busConfigured) {
                extdev->busType_u.i2c.address = rangefinderConfig()->rangefinder_i2c_address;
            }
            break;
        default:
            break;
    }
#endif

    switch (rangefinderHardwareToUse) {
        case RANGEFINDER_HCSR04:
#ifdef USE_RANGEFINDER_HCSR04
            {
                if (hcsr04Detect(dev, sonarConfig())) {   // FIXME: Do actual detection if HC-SR04 is plugged in
                    rangefinderHardware = RANGEFINDER_HCSR04;
                    rescheduleTask(TASK_RANGEFINDER, TASK_PERIOD_MS(RANGEFINDER_HCSR04_TASK_PERIOD_MS));
                }
            }
#endif
            break;

#if defined(USE_RANGEFINDER_TF)
        case RANGEFINDER_TFMINI:
        case RANGEFINDER_TF02:
        case RANGEFINDER_TFNOVA:
            if (lidarTFDetect(dev, rangefinderHardwareToUse)) {
                rangefinderHardware = rangefinderHardwareToUse;
                rescheduleTask(TASK_RANGEFINDER, TASK_PERIOD_MS(dev->delayMs));
            }
#endif
            break;

#if defined(USE_RANGEFINDER_NOOPLOOP)
        case RANGEFINDER_NOOPLOOP_F2:
        case RANGEFINDER_NOOPLOOP_F2P:
        case RANGEFINDER_NOOPLOOP_F2PH:
        case RANGEFINDER_NOOPLOOP_F:
        case RANGEFINDER_NOOPLOOP_FP:
        case RANGEFINDER_NOOPLOOP_F2MINI:
            if (nooploopDetect(dev, rangefinderHardwareToUse)) {
                rangefinderHardware = rangefinderHardwareToUse;
                rescheduleTask(TASK_RANGEFINDER, TASK_PERIOD_MS(dev->delayMs));
            }
            break;
#endif

#if defined(USE_RANGEFINDER_MT)
        case RANGEFINDER_MTF01:
        case RANGEFINDER_MTF02:
        case RANGEFINDER_MTF01P:
        case RANGEFINDER_MTF02P:
            if (mtRangefinderDetect(dev, rangefinderHardwareToUse)) {
                rangefinderHardware = rangefinderHardwareToUse;
                rescheduleTask(TASK_RANGEFINDER, TASK_PERIOD_MS(dev->delayMs));
            }
            break;
#endif

#if defined(USE_RANGEFINDER_PB04)
        case RANGEFINDER_PB04:
            if (pb04RangefinderDetect(dev)) {
                rangefinderHardware = RANGEFINDER_PB04;
                rescheduleTask(TASK_RANGEFINDER, TASK_PERIOD_MS(RANGEFINDER_PB04_TASK_PERIOD_MS));
            }
            break;
#endif

#if defined(USE_RANGEFINDER_UPT1)
        case RANGEFINDER_UPT1:
            if (rangefinderUPT1Detect(dev)) {
                rangefinderHardware = RANGEFINDER_UPT1;
                rescheduleTask(TASK_RANGEFINDER, TASK_PERIOD_MS(RANGEFINDER_UPT1_TASK_PERIOD_MS));
            }
            break;
#endif

#if defined(USE_RANGEFINDER_VL53L0X)
        case RANGEFINDER_VL53L0X:
            if (vl53l0xDetect(dev)) {
                rangefinderHardware = RANGEFINDER_VL53L0X;
                rescheduleTask(TASK_RANGEFINDER, TASK_PERIOD_MS(RANGEFINDER_VL53L0X_TASK_PERIOD_MS));
            }
            break;
#endif

        case RANGEFINDER_NONE:
            rangefinderHardware = RANGEFINDER_NONE;
            break;

        default:
            rangefinderHardware = RANGEFINDER_NONE;
            break;
    }

    if (rangefinderHardware == RANGEFINDER_NONE) {
        sensorsClear(SENSOR_RANGEFINDER);
        return false;
    }

    detectedSensors[SENSOR_INDEX_RANGEFINDER] = rangefinderHardware;
    sensorsSet(SENSOR_RANGEFINDER);
    return true;
}

void rangefinderResetDynamicThreshold(void)
{
    rangefinder.snrThresholdReached = false;
    rangefinder.dynamicDistanceThreshold = 0;
}

bool rangefinderInit(void)
{
    if (!rangefinderDetect(&rangefinder.dev, rangefinderConfig()->rangefinder_hardware)) {
        return false;
    }

    rangefinder.dev.init(&rangefinder.dev);
    rangefinder.rawAltitude = RANGEFINDER_OUT_OF_RANGE;
    rangefinder.calculatedAltitude = RANGEFINDER_OUT_OF_RANGE;
    rangefinder.maxTiltCos = cos_approx(DECIDEGREES_TO_RADIANS(rangefinder.dev.detectionConeExtendedDeciDegrees / 2.0f));
    rangefinder.lastValidResponseTimeMs = millis();
    rangefinder.lastDataTimeUs = 0;
    rangefinder.dataIntervalUs = 0;
    rangefinder.snr = 0;

    rangefinderResetDynamicThreshold();

    // XXX Interface to CF/BF legacy(?) altitude estimation code.
    // XXX Will be gone once iNav's estimator is ported.
    rangefinderMaxRangeCm = rangefinder.dev.maxRangeCm;
    rangefinderMaxAltWithTiltCm = rangefinderMaxRangeCm * rangefinder.maxTiltCos;
    rangefinderCfAltCm = rangefinder.dev.maxRangeCm / 2 ; // Complimentary Filter altitude

    return true;
}

static int32_t applyMedianFilter(int32_t newReading)
{
    #define DISTANCE_SAMPLES_MEDIAN 5
    static int32_t filterSamples[DISTANCE_SAMPLES_MEDIAN];
    static int filterSampleIndex = 0;
    static bool medianFilterReady = false;

    if (newReading > RANGEFINDER_OUT_OF_RANGE) {// only accept samples that are in range
        filterSamples[filterSampleIndex] = newReading;
        ++filterSampleIndex;
        if (filterSampleIndex == DISTANCE_SAMPLES_MEDIAN) {
            filterSampleIndex = 0;
            medianFilterReady = true;
        }
    }
    return medianFilterReady ? quickMedianFilter5(filterSamples) : newReading;
}

static int16_t computePseudoSnr(int32_t newReading)
{
    #define SNR_SAMPLES 5
    static int16_t snrSamples[SNR_SAMPLES];
    static uint8_t snrSampleIndex = 0;
    static int32_t previousReading = RANGEFINDER_OUT_OF_RANGE;
    static bool snrReady = false;
    int16_t pseudoSnr = 0;

    const int delta = newReading - previousReading;
    snrSamples[snrSampleIndex] = constrain(delta * delta / 10, 0, 6400);
    ++snrSampleIndex;
    if (snrSampleIndex == SNR_SAMPLES) {
        snrSampleIndex = 0;
        snrReady = true;
    }

    previousReading = newReading;

    if (snrReady) {

        for (uint8_t i = 0; i < SNR_SAMPLES; i++) {
            pseudoSnr += snrSamples[i];
        }

        return constrain(pseudoSnr, 0, 32000);
    } else {
        return RANGEFINDER_OUT_OF_RANGE;
    }
}

/*
 * This is called periodically by the scheduler
 */
void rangefinderUpdate(void)
{
    if (rangefinder.dev.update) {
        rangefinder.dev.update(&rangefinder.dev);
    }
}

static bool isSurfaceAltitudeValid(void)
{

    /*
     * Preconditions: raw and calculated altidude > 0
     * SNR lower than threshold
     */
    if (
        rangefinder.calculatedAltitude > 0 &&
        rangefinder.rawAltitude > 0 &&
        rangefinder.snr < RANGEFINDER_DYNAMIC_THRESHOLD
    ) {

        /*
         * When critical altitude was determined, distance reported by rangefinder
         * has to be lower than it to assume healthy readout
         */
        if (rangefinder.snrThresholdReached) {
            return (rangefinder.rawAltitude < rangefinder.dynamicDistanceThreshold);
        } else {
            return true;
        }

    } else {
        return false;
    }

}

/**
 * Get the last distance measured by the sonar in centimeters. When the ground is too far away, RANGEFINDER_OUT_OF_RANGE is returned.
 */
bool rangefinderProcess(timeUs_t nowUs, float cosTiltAngle)
{
    if (rangefinder.dev.read) {
        const int32_t distance = rangefinder.dev.read(&rangefinder.dev);

        // If driver reported no new measurement - don't do anything
        if (distance == RANGEFINDER_NO_NEW_DATA) {
            return false;
        }

        // Timestamp actual device samples, so that consumers can measure the true
        // hardware data rate rather than the (possibly faster) driver poll rate
        if (rangefinder.lastDataTimeUs != 0) {
            const timeDelta_t intervalUs = cmpTimeUs(nowUs, rangefinder.lastDataTimeUs);
            if (intervalUs > 0) {
                rangefinder.dataIntervalUs = intervalUs;
            }
        }
        rangefinder.lastDataTimeUs = nowUs;

        if (distance >= 0) {
            rangefinder.lastValidResponseTimeMs = millis();
            rangefinder.rawAltitude = applyMedianFilter(distance);
        } else if (distance == RANGEFINDER_OUT_OF_RANGE) {
            rangefinder.lastValidResponseTimeMs = millis();
            rangefinder.rawAltitude = RANGEFINDER_OUT_OF_RANGE;
        }
        else {
            // Invalid response / hardware failure
            rangefinder.rawAltitude = RANGEFINDER_HARDWARE_FAILURE;
        }

        rangefinder.snr = computePseudoSnr(distance);

        if (rangefinder.snrThresholdReached == false && rangefinder.rawAltitude > 0) {

            if (rangefinder.snr < RANGEFINDER_DYNAMIC_THRESHOLD && rangefinder.dynamicDistanceThreshold < rangefinder.rawAltitude) {
                rangefinder.dynamicDistanceThreshold = rangefinder.rawAltitude * RANGEFINDER_DYNAMIC_FACTOR / 100;
            }

            if (rangefinder.snr >= RANGEFINDER_DYNAMIC_THRESHOLD) {
                rangefinder.snrThresholdReached = true;
            }

        }

        DEBUG_SET(DEBUG_RANGEFINDER, 3, rangefinder.snr);  //!< Signal Quality

        DEBUG_SET(DEBUG_RANGEFINDER_QUALITY, 0, rangefinder.rawAltitude);               //!< Raw Altitude [unit:cm]
        DEBUG_SET(DEBUG_RANGEFINDER_QUALITY, 1, rangefinder.snrThresholdReached);       //!< Signal Quality Threshold Reached
        DEBUG_SET(DEBUG_RANGEFINDER_QUALITY, 2, rangefinder.dynamicDistanceThreshold);  //!< Dynamic Distance Threshold [unit:cm]
        DEBUG_SET(DEBUG_RANGEFINDER_QUALITY, 3, isSurfaceAltitudeValid());              //!< Surface Altitude Valid

    }
    else {
        // Bad configuration
        rangefinder.rawAltitude = RANGEFINDER_OUT_OF_RANGE;
    }

    /**
    * Apply tilt correction to the given raw sonar reading in order to compensate for the tilt of the craft when estimating
    * the altitude. Returns the computed altitude in centimeters.
    *
    * When the ground is too far away or the tilt is too large, RANGEFINDER_OUT_OF_RANGE is returned.
    */
    DEBUG_SET(DEBUG_RANGEFINDER, 4, lrintf(cosTiltAngle * 1000.0f));            //!< Cosine Of Tilt Angle [unit:0.001]
    DEBUG_SET(DEBUG_RANGEFINDER, 5, lrintf(rangefinder.maxTiltCos * 1000.0f));  //!< Max Usable Tilt Cosine [unit:0.001]
    if (cosTiltAngle < rangefinder.maxTiltCos || rangefinder.rawAltitude < 0) {
        rangefinder.calculatedAltitude = RANGEFINDER_OUT_OF_RANGE;
    } else {
        rangefinder.calculatedAltitude = rangefinder.rawAltitude * cosTiltAngle;
    }

    DEBUG_SET(DEBUG_RANGEFINDER, 1, rangefinder.rawAltitude);         //!< Raw Altitude [unit:cm]
    DEBUG_SET(DEBUG_RANGEFINDER, 2, rangefinder.calculatedAltitude);  //!< Tilt Corrected Altitude [unit:cm]

    return true;
}

/**
 * Get the latest altitude that was computed, or RANGEFINDER_OUT_OF_RANGE if sonarCalculateAltitude
 * has never been called.
 */
int32_t rangefinderGetLatestAltitude(void)
{
    return rangefinder.calculatedAltitude;
}

int32_t rangefinderGetLatestRawAltitude(void)
{
    return rangefinder.rawAltitude;
}

timeUs_t rangefinderGetLatestSampleTimeUs(void)
{
    return rangefinder.lastDataTimeUs;
}

timeDelta_t rangefinderGetSampleIntervalUs(void)
{
    return rangefinder.dataIntervalUs;
}

bool rangefinderIsHealthy(void)
{
    return (millis() - rangefinder.lastValidResponseTimeMs) < RANGEFINDER_HARDWARE_TIMEOUT_MS;
}
#endif

