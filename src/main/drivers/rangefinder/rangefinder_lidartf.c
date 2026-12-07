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

#include "platform.h"

#ifdef USE_RANGEFINDER_TF

#include "build/debug.h"
#include "build/build_config.h"

#include "io/serial.h"

#include "drivers/time.h"
#include "drivers/rangefinder/rangefinder.h"
#include "drivers/rangefinder/rangefinder_lidartf.h"

#include "sensors/rangefinder.h"

typedef struct {
    rangefinderType_e rfType;
    uint16_t rangeMin;
    uint16_t rangeMax;
} lidarTFInfo_t;


static const lidarTFInfo_t *devInfo = NULL;
static const lidarTFInfo_t devInfos[] = {
    { .rfType = RANGEFINDER_TFMINI, .rangeMin = 40, .rangeMax = 1200},
    { .rfType = RANGEFINDER_TF02,   .rangeMin = 40, .rangeMax = 2200},
    { .rfType = RANGEFINDER_TFNOVA, .rangeMin = 10, .rangeMax = 1400},
    { .rfType = RANGEFINDER_TF02PRO, .rangeMin = 10, .rangeMax = 4000},
    { .rfType = RANGEFINDER_TFMINIS, .rangeMin = 10, .rangeMax = 1200},
    { .rfType = RANGEFINDER_TFLUNA, .rangeMin = 20, .rangeMax = 800},
    { .rfType = RANGEFINDER_TFS20L, .rangeMin = 20, .rangeMax = 2000}
};

#define TF_FRAME_LENGTH    6             // Excluding sync bytes (0x59) x 2 and checksum
#define TF_FRAME_SYNC_BYTE 0x59
#define TF_TIMEOUT_MS      (100 * 2)
#define TF_TASK_PERIOD_MS  10

//
// Benewake TFmini frame format
// Byte Off Description
// 1    -   SYNC
// 2    -   SYNC
// 3    0   Measured distance (LSB)
// 4    1   Measured distance (MSB)
// 5    2   Signal strength (LSB)
// 6    3   Signal strength (MSB)
// 7    4   Integral time
// 8    5   Reserved
// 9    -   Checksum (Unsigned 8-bit sum of bytes 0~7)
//
// Credibility
// 1. If distance is 12m (1200cm), then OoR.
//
#define TF_MINI_FRAME_INTEGRAL_TIME 4

//
// Benewake TF02 frame format (From SJ-GU-TF02-01 Version: A01)
// Byte Off Description
// 1    -   SYNC
// 2    -   SYNC
// 3    0   Measured distance (LSB)
// 4    1   Measured distance (MSB)
// 5    2   Signal strength (LSB)
// 6    3   Signal strength (MSB)
// 7    4   SIG (Reliability in 1~8, less than 7 is unreliable)
// 8    5   TIME (Exposure time, 3 or 6)
// 9    -   Checksum (Unsigned 8-bit sum of bytes 0~7)
//
// Credibility
// 1. If SIG is less than 7, unreliable
// 2. If distance is 22m (2200cm), then OoR.
//
#define TF_02_FRAME_SIG 4

//
// Benewake TFnova frame format
// Byte Off Description
// 1    -   SYNC
// 2    -   SYNC
// 3    0   Measured distance (LSB)
// 4    1   Measured distance (MSB)
// 5    2   Signal strength (LSB)
// 6    3   Signal strength (MSB)
// 7    4   Temp (Chip Temperature, degrees Celsius)
// 8    5   Confidence (Confidence level 0-100)
// 9    -   Checksum (Unsigned 8-bit sum of bytes 0~7)
//
// Credibility
// 1. If Confidence level < 90, unreliable
// 2. If distance is 14m (1400cm), then OoR.

#define TF_NOVA_FRAME_CONFIDENCE 5

//
// Benewake TF02-Pro frame format
// Byte Off Description
// 1    -   SYNC
// 2    -   SYNC
// 3    0   Measured distance (LSB)
// 4    1   Measured distance (MSB)
// 5    2   Signal strength (LSB)
// 6    3   Signal strength (MSB)
// 7    4   Chip Temperature (LSB)
// 8    5   Chip Temperature (MSB)
// 9    -   Checksum (Unsigned 8-bit sum of bytes 0~7)
//
// Credibility
// 1. If Signal Strength == 65535, then its over-exposure and unreliable data
// 2. If distance is more than 40m (4000cm), then OoR.

//
// Benewake TFmini-S frame format
// Byte Off Description
// 1    -   SYNC
// 2    -   SYNC
// 3    0   Measured distance (LSB)
// 4    1   Measured distance (MSB)
// 5    2   Signal strength (LSB)
// 6    3   Signal strength (MSB)
// 7    4   Chip Temperature (LSB)
// 8    5   Chip Temperature (MSB)
// 9    -   Checksum (Unsigned 8-bit sum of bytes 0~7)
//
// Credibility
// 1. If Signal Strength < 100 then Measured Distance == 65535 (-1), data is unreliable
// 2. If Signal Strength == 65535 (-1) then Measured Distance == 65534 (-2), data is unreliable
// 3. If Measured Distance == 65532 (-4) and Signal Strength == other value then, data is unreliable
// Under the above all three conditions, its OoR or unreliable.

//
// Benewake TFLuna frame format
// Byte Off Description
// 1    -   SYNC
// 2    -   SYNC
// 3    0   Measured distance (LSB)
// 4    1   Measured distance (MSB)
// 5    2   Signal strength (LSB)
// 6    3   Signal strength (MSB)
// 7    4   Chip Temperature (LSB)
// 8    5   Chip Temperature (MSB)
// 9    -   Checksum (Unsigned 8-bit sum of bytes 0~7)
//
// Credibility
// 1. If Signal Strength < 100 or Signal Strength == 65535 (Overexposure) then Measured Distance == 0, data is unreliable
// 2. Any distance value lower than 20cm or greater than 800cm might be unreliable.
// 3. Normally, Signal Strength should not be above 30000. When it is above 32768, it indicates that TF-Luna
//    has detected an ambient light overexposure, for instance, when it faces the sun in outside.
// 4. Under the above all three conditions, its OoR or unreliable.

//
// Benewake TFS20-L frame format
// Byte Off Description
// 1    -   SYNC
// 2    -   SYNC
// 3    0   Measured distance (LSB)
// 4    1   Measured distance (MSB)
// 5    2   Signal strength (LSB)
// 6    3   Signal strength (MSB)
// 7    4   Chip Temperature (LSB)
// 8    5   Chip Temperature (MSB)
// 9    -   Checksum (Unsigned 8-bit sum of bytes 0~7)
//
// 1. If Signal Strength < 100 or Signal Strength == 65535 or Measured Distance == 0 or == 65535, data is unreliable
// 2. Any distance value lower than 20cm or greater than 2000cm might be unreliable.

#define TF_DETECTION_CONE_DECIDEGREES 900  // TODO

static serialPort_t *tfSerialPort = NULL;

typedef enum {
    TF_FRAME_STATE_WAIT_START1,
    TF_FRAME_STATE_WAIT_START2,
    TF_FRAME_STATE_READING_PAYLOAD,
    TF_FRAME_STATE_WAIT_CKSUM,
} tfFrameState_e;

static tfFrameState_e tfFrameState;
static uint8_t tfFrame[TF_FRAME_LENGTH];
static uint8_t tfReceivePosition;

// TFmini and TF02
// Command for 100Hz sampling (10msec interval)
// At 100Hz scheduling, skew will cause 10msec delay at the most.
// This command format does not match latest Benewake documentation
static const uint8_t tfConfigCmd[] = { 0x42, 0x57, 0x02, 0x00, 0x00, 0x00, 0x01, 0x06 };

static int lidarTFValue;
static unsigned lidarTFerrors = 0;


static const lidarTFInfo_t* findInfo(rangefinderType_e rfType)
{
    for (const lidarTFInfo_t* p = devInfos; p < ARRAYEND(devInfos); p++) {
        if (p->rfType == rfType) {
            return p;
        }
    }
    return NULL;
}

// configure/reconfigure device
// may be called multiple times (when frames are missing)
static void lidarTFConfig(rangefinderDev_t *dev, const lidarTFInfo_t* inf)
{
    UNUSED(dev);
    switch (inf->rfType) {
    case RANGEFINDER_TFMINI:
    case RANGEFINDER_TF02:
        serialWriteBuf(tfSerialPort, tfConfigCmd, sizeof(tfConfigCmd));
        break;
    default:
        break;
    }
}

static void lidarTFInit(rangefinderDev_t *dev)
{
    UNUSED(dev);

    tfFrameState = TF_FRAME_STATE_WAIT_START1;
    tfReceivePosition = 0;
}

static int tfProcessFrame(const uint8_t* frame, int len)
{
    UNUSED(len);
    uint16_t distance = frame[0] | (frame[1] << 8);
    uint16_t strength = frame[2] | (frame[3] << 8);

    DEBUG_SET(DEBUG_LIDAR_TF, 0, distance);  //!< Distance [unit:cm]
    DEBUG_SET(DEBUG_LIDAR_TF, 1, strength);  //!< Signal Strength
    DEBUG_SET(DEBUG_LIDAR_TF, 2, frame[4]);  //!< Frame Byte 4
    DEBUG_SET(DEBUG_LIDAR_TF, 3, frame[5]);  //!< Frame Byte 5

    // common distance check
    if (distance < devInfo->rangeMin || distance > devInfo->rangeMax) {
        return RANGEFINDER_OUT_OF_RANGE;
    }

    switch (devInfo->rfType) {
    case RANGEFINDER_TFMINI:
        if (frame[TF_MINI_FRAME_INTEGRAL_TIME] == 7) {
            // When integral time is long (7), measured distance tends to be longer by 12~13.
            distance -= 13;
        }
        break;
    case RANGEFINDER_TF02:
        if (frame[TF_02_FRAME_SIG] < 7) {
            return RANGEFINDER_OUT_OF_RANGE;

        }
        break;
    case RANGEFINDER_TFNOVA:
        if (frame[TF_NOVA_FRAME_CONFIDENCE] < 90) {
            return RANGEFINDER_OUT_OF_RANGE;
        }
        break;
    case RANGEFINDER_TF02PRO:
        if (strength == 65535 || distance >= 4000) {
            return RANGEFINDER_OUT_OF_RANGE;
        }
        break;
    case RANGEFINDER_TFMINIS:
        if ( (strength < 100 && distance == 65535) || (strength == 65535 && distance == 65534) || distance == 65532) {
            return RANGEFINDER_OUT_OF_RANGE;
        }
        break;
    case RANGEFINDER_TFLUNA:
        if ( (strength < 100 && distance == 65535) || (strength == 65535 && distance == 0) || strength < 100) {
            return RANGEFINDER_OUT_OF_RANGE;
        }
        break;
    case RANGEFINDER_TFS20L:
        if ( (strength < 100) || (strength == 65535) || (distance == 0) || (distance == 65535)) {
            return RANGEFINDER_OUT_OF_RANGE;
        }
        break;
    default:
        return RANGEFINDER_HARDWARE_FAILURE;  // internal error
    }
    // distance is valid
    return distance;
}

static void lidarTFUpdate(rangefinderDev_t *dev)
{
    static timeMs_t lastFrameReceivedMs = 0;
    static timeMs_t lastReconfMs = 0;
    const timeMs_t timeNowMs = millis();

    if (tfSerialPort == NULL || devInfo == NULL) {
        return;
    }

    while (serialRxBytesWaiting(tfSerialPort)) {
        uint8_t c = serialRead(tfSerialPort);
        switch (tfFrameState) {
        case TF_FRAME_STATE_WAIT_START1:
            if (c == TF_FRAME_SYNC_BYTE) {
                tfFrameState = TF_FRAME_STATE_WAIT_START2;
            }
            break;

        case TF_FRAME_STATE_WAIT_START2:
            if (c == TF_FRAME_SYNC_BYTE) {
                tfFrameState = TF_FRAME_STATE_READING_PAYLOAD;
            } else {
                tfFrameState = TF_FRAME_STATE_WAIT_START1;
            }
            break;

        case TF_FRAME_STATE_READING_PAYLOAD:
            tfFrame[tfReceivePosition++] = c; // Read single byte
            if (tfReceivePosition == TF_FRAME_LENGTH) {
                tfFrameState = TF_FRAME_STATE_WAIT_CKSUM;
            }
            break;

        case TF_FRAME_STATE_WAIT_CKSUM: {
            uint8_t cksum = TF_FRAME_SYNC_BYTE + TF_FRAME_SYNC_BYTE;  // SYNC bytes are checksummed too, but not stored
            for (int i = 0; i < TF_FRAME_LENGTH; i++) {
                cksum += tfFrame[i];
            }

            if (c == cksum) {
                lidarTFValue = tfProcessFrame(tfFrame, TF_FRAME_LENGTH);
                lastFrameReceivedMs = timeNowMs; // Record arrival time (ms) of the latest frame
            } else {
                // Checksum error. Simply ignore the current frame.
                ++lidarTFerrors;
                DEBUG_SET(DEBUG_LIDAR_TF, 4, lidarTFerrors);  //!< Checksum Error Count
            }
            tfFrameState = TF_FRAME_STATE_WAIT_START1;
            tfReceivePosition = 0;
            break;
        }
        }
    }

    // If valid frame hasn't been received for more than a timeout, try reinit.
    if (cmp32(timeNowMs, lastFrameReceivedMs) > TF_TIMEOUT_MS
        && cmp32(timeNowMs, lastReconfMs) > 500) {
        lidarTFConfig(dev, devInfo); // Only called for TF02
        lastReconfMs = timeNowMs;    // delay sensor reconf
    }
}

// Return most recent device output in cm
// TODO - handle timeout; return value only once (see lidarMT)
static int32_t lidarTFGetDistance(rangefinderDev_t *dev)
{
    UNUSED(dev);

    return lidarTFValue;
}

bool lidarTFDetect(rangefinderDev_t *dev, rangefinderType_e rfType)
{
    const lidarTFInfo_t* inf = findInfo(rfType);
    if (!inf) {
        return false; // supplied rfType is not TF
    }

    const serialPortIdentifier_e port = rangefinderConfig()->rangefinder_uart;
    if (port == SERIAL_PORT_NONE) {
        return false;
    }

    tfSerialPort = openSerialPort(port, FUNCTION_LIDAR, NULL, NULL, 115200, MODE_RXTX, 0);
    if (tfSerialPort == NULL) {
        return false;
    }

    dev->delayMs = TF_TASK_PERIOD_MS;
    dev->maxRangeCm = inf->rangeMax;

     // Used in computing rangefinderMaxAltWithTiltCm and maxTiltCos
    dev->detectionConeDeciDegrees = TF_DETECTION_CONE_DECIDEGREES;
    dev->detectionConeExtendedDeciDegrees = TF_DETECTION_CONE_DECIDEGREES;

    dev->init = &lidarTFInit;
    dev->update = &lidarTFUpdate;
    dev->read = &lidarTFGetDistance;

    devInfo = inf;

    // configure device
    lidarTFConfig(dev, devInfo);

    return true;
}

#endif
