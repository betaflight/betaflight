/*
 * This file is part of Betaflight and INAV
 *
 * Betaflight and INAV are free software. You can
 * redistribute this software and/or modify this software under
 * the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License,
 * or (at your option) any later version.
 *
 * Betaflight and INAV are distributed in the hope that
 * they will be useful, but WITHOUT ANY WARRANTY; without even the
 * implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR
 * PURPOSE. See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

#ifdef USE_RANGEFINDER_MT

#include "build/build_config.h"

#include "common/crc.h"
#include "common/maths.h"
#include "common/utils.h"

#include "drivers/time.h"

#include "drivers/rangefinder/rangefinder_lidarmt.h"
#include "sensors/rangefinder.h"

#include "io/serial.h"

#include "msp/msp_protocol_v2_common.h"

#include "drivers/opticalflow/opticalflow.h"
#include "sensors/opticalflow.h"

// MicoAir MTF-01 family, driven in the module's own Micolink protocol.
//
// See https://github.com/micoair/MTF-01_USER_MANUAL for the module itself.  It
// names the protocol but publishes no frame format, switching being a job for
// the vendor's Windows tool, so the format here is taken from a reverse
// engineered reference, https://github.com/GlassOnTin/mtf01-protocol, whose
// author verified the framing, the heartbeat exchange and the streaming
// payload against an MTF-01 on hardware 10, firmware 1.1.0.
//
// Micolink is preferred to the module's MSP output:
//
//  - Micolink reports flow as a velocity, already divided by the window the
//    module measured it over.  MSP gives only the motion, so the window has to
//    be estimated from the frame period.
//  - Range and flow travel in the same frame, so the range always describes the
//    instant the flow was measured.
//
// Modules that emulate this family, such as the BETAFPV BTF01, do so with its
// MSPv2 messages and have no Micolink, and an MTF module pinned to MSP with the
// vendor tool does not change over either.  Those messages are therefore read
// too, here rather than by the MSP subsystem:
// mspSerialProcess() takes one packet per TASK_SERIAL tick, and the module
// fills more than that, so frames would queue and be dropped.
#define MT_BAUDRATE                 115200

// Frame: head, device id, system id, message id, sequence, payload length,
// payload, then a checksum that is the 8-bit sum of everything before it.
#define MICOLINK_HEAD               0xEF
#define MICOLINK_MAX_PAYLOAD        64
#define MICOLINK_HEADER_SIZE        6
#define MICOLINK_MAX_FRAME          (MICOLINK_HEADER_SIZE + MICOLINK_MAX_PAYLOAD + 1)

#define MICOLINK_DEV_PC_GCS         1
#define MICOLINK_MSG_HEARTBEAT      1
#define MICOLINK_MSG_RANGE_SENSOR   81

// RANGE_SENSOR payload, 20 bytes, little-endian:
//   0  time_ms       uint32
//   4  distance      uint32, millimetres; 0 means no reading
//   8  strength      uint8
//   9  precision     uint8
//  10  dis_status    uint8, 1 when the distance is usable
//  11  reserved
//  12  flow_vel_x    int16, cm/s at 1m of height
//  14  flow_vel_y    int16, cm/s at 1m of height
//  16  flow_quality  uint8
//  17  flow_status   uint8, 1 when the flow is usable
//  18  reserved
#define MICOLINK_RANGE_SENSOR_LEN   20
#define MICOLINK_STATUS_OK          1

// A velocity quoted at one metre of height is an angular rate in disguise: at
// that height ground speed and angular rate are numerically equal, so dividing
// out the centimetres leaves radians per second, whatever the real height.
#define MT_FLOW_CM_S_PER_RAD_S      100.0f

// The module picks its output protocol from the traffic it sees when left at
// the factory AUTO setting, which is why it answered MSP for as long as this
// driver spoke MSP at it.  Heartbeats are what ask it for Micolink instead; the
// reference found a unit answered a rapid burst rather than the vendor tool's
// 1Hz, so one goes out per task cycle until the module starts streaming.
// Resumed if it ever falls silent for this long, so that a module restarting
// under a running FC is asked again.
#define MT_HEARTBEAT_SILENCE_MS     1000
// A module in AUTO can start out in MSP, so MSP frames alone do not stop the
// heartbeats.  One that is still sending MSP after being asked for this long
// has no Micolink to offer, and is left alone.
#define MT_HEARTBEAT_MSP_BURST_MS   5000
#define MT_HEARTBEAT_PAYLOAD_LEN    13
// What the vendor tool puts in a host heartbeat; only the model hint is
// anything but a constant, and the module answers a heartbeat whatever it says.
#define MT_HEARTBEAT_MODEL_HINT     30

// MSPv2 frame: '$' 'X' '<', flag, function (uint16), payload size (uint16),
// payload, then CRC8 DVB-S2 over everything from the flag on.
//   MSP2_SENSOR_RANGEFINDER_LIDARMT: quality uint8, distance int32 in mm,
//                                    negative for no reading
//   MSP2_SENSOR_OPTICALFLOW_MT:      quality uint8, motionX int32, motionY int32
#define MT_MSP_HEAD                 '$'
#define MT_MSP_HEADER_SIZE          8
#define MT_MSP_CRC_START            3
#define MT_MSP_MAX_PAYLOAD          16
#define MT_MSP_RANGE_LEN            5
#define MT_MSP_FLOW_LEN             9

// Motion units per radian, measured on a BTF01 from rotation-only moves at two
// heights: 225 about pitch and 232 about roll.
#define MT_MSP_FLOW_UNITS_PER_RAD   228.0f
// Larger than any real motion; keeps a bad frame from overflowing the sums.
#define MT_MSP_FLOW_MAX_MOTION      INT16_MAX
// The frame period is averaged over the arrivals, which evens out the jitter of
// the task that reads them.  Gaps outside these limits are not a frame period.
#define MT_MSP_PERIOD_MIN_US        5000
#define MT_MSP_PERIOD_MAX_US        200000
#define MT_MSP_PERIOD_SAMPLES       50
// Range has a message of its own, so it can be missing while flow arrives.
#define MT_MSP_RANGE_MAX_AGE_US     100000

#define MT_OPTICALFLOW_MIN_RANGE 80  // mm
#define MT_OPFLOW_MIN_QUALITY_THRESHOLD 30
// Sensor latency: a flow sample reports motion from this long ago (integration
// window, image processing and transport), so the rotation compensation uses a
// gyro reading of that age. It is a property of the sensor pipeline, so it is
// an absolute time rather than a count of frames or samples, which would make
// it depend on the rate the device or the flow task happens to run at. One gyro
// reading is kept per flow sample, so the history spans
// MT_OPFLOW_GYRO_DELAY_US / frame period entries.
//
// Measured on an MTF01 by correlating reported flow against gyro over
// rotation-only moves read over this protocol: the flow best matches the gyro
// averaged over the 10ms window ending 25-30ms ago, so the centre of what it
// reports is about 30ms old, and replaying the matching below agrees at 30ms
// with little to choose between 25ms and 40ms.
//
// An earlier 65000 came from the same measurement made over MSP, where frames
// queued in the port and arrived stale; that queueing, not the sensor, was most
// of the difference, exactly as it was on the PB04.
#define MT_OPFLOW_GYRO_DELAY_US 30000
// The same measurement on a BTF01 read over MSP on its own port: 58-60ms.
#define MT_MSP_OPFLOW_GYRO_DELAY_US 59000

typedef enum {
    MT_PROTOCOL_NONE,
    MT_PROTOCOL_MICOLINK,
    MT_PROTOCOL_MSP,
} mtProtocol_e;

static opticalflowData_t opticalflowSensorData = {0};

static bool hasRFNewData = false;
static mtRangefinderData_t rfSensorData = {RANGEFINDER_NO_NEW_DATA, 0};
static const MTRangefinderConfig * deviceConf = NULL;

static serialPort_t *mtSerialPort = NULL;
static timeMs_t mtLastFrameMs = 0;      // Micolink only, it paces the heartbeats
static timeMs_t mtMspFirstFrameMs = 0;  // start of the current run of MSP frames
static timeMs_t mtMspLastFrameMs = 0;
static mtProtocol_e mtProtocol = MT_PROTOCOL_NONE;
static uint8_t mtHeartbeatSeq = 0;

static uint8_t mtFrameBuf[MICOLINK_MAX_FRAME];  // the longer of the two formats
static unsigned mtFramePos = 0;
static unsigned mtFrameSize = 0;

// Frames are averaged: several can be waiting when a task runs late, and each is
// its own estimate of the same quantity.  Micolink frames hold a rate, MSP
// frames the motion over one frame period.
static int32_t flowSumX = 0;
static int32_t flowSumY = 0;
static uint32_t flowQualitySum = 0;
static unsigned flowFrames = 0;
static unsigned flowPackets = 0;
static timeUs_t flowLatestUs = 0;

static float mspPeriodUs = 0.0f;        // 0 until it has been measured
static unsigned mspPeriodSamples = 0;
static timeUs_t mspPeriodPollUs = 0;    // last poll that found flow frames
static unsigned mspPollFlowFrames = 0;

// Initialize the table with values for each rangefinder type
static const MTRangefinderConfig rangefinderConfigs[] = {
    { .deviceType = RANGEFINDER_MTF01,  .delayMs = 10, .maxRangeCm = 800  },
    { .deviceType = RANGEFINDER_MTF02,  .delayMs = 20, .maxRangeCm = 250  },
    { .deviceType = RANGEFINDER_MTF01P, .delayMs = 10, .maxRangeCm = 1200 },
    { .deviceType = RANGEFINDER_MTF02P, .delayMs = 20, .maxRangeCm = 600  },
};

const MTRangefinderConfig* getMTRangefinderDeviceConf(rangefinderType_e mtRangefinderToUse) {
    for (const MTRangefinderConfig* cfg =  rangefinderConfigs; cfg < ARRAYEND(rangefinderConfigs); cfg++) {
        if (cfg->deviceType == mtRangefinderToUse) {
            return cfg;
        }
    }
    return NULL;
}

static uint32_t mtReadU32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int16_t mtReadS16(const uint8_t *p) {
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/*
 * Ask the module to speak Micolink.
 *
 * Nothing is written once it is streaming; the heartbeat is only how a module
 * sitting in AUTO is told what is listening to it.
 */
static void mtSendHeartbeat(void) {
    uint8_t frame[MICOLINK_HEADER_SIZE + MT_HEARTBEAT_PAYLOAD_LEN + 1];
    const uint32_t nowMs = millis();
    unsigned i = 0;

    frame[i++] = MICOLINK_HEAD;
    frame[i++] = MICOLINK_DEV_PC_GCS;
    frame[i++] = 0;                         // system id
    frame[i++] = MICOLINK_MSG_HEARTBEAT;
    frame[i++] = mtHeartbeatSeq++;
    frame[i++] = MT_HEARTBEAT_PAYLOAD_LEN;

    frame[i++] = nowMs & 0xFF;
    frame[i++] = (nowMs >> 8) & 0xFF;
    frame[i++] = (nowMs >> 16) & 0xFF;
    frame[i++] = (nowMs >> 24) & 0xFF;
    frame[i++] = MT_HEARTBEAT_MODEL_HINT;
    frame[i++] = 0;
    frame[i++] = 1;
    frame[i++] = 0;
    frame[i++] = 1;
    frame[i++] = 0;                         // trailing uint32, always zero
    frame[i++] = 0;
    frame[i++] = 0;
    frame[i++] = 0;

    uint8_t checksum = 0;
    for (unsigned k = 0; k < i; k++) {
        checksum += frame[k];
    }
    frame[i++] = checksum;

    serialWriteBuf(mtSerialPort, frame, i);
}

static void mtResetFlowSums(void) {
    flowSumX = 0;
    flowSumY = 0;
    flowQualitySum = 0;
    flowFrames = 0;
    flowPackets = 0;
}

static void mtSetProtocol(mtProtocol_e protocol) {
    if (mtProtocol == protocol) {
        return;
    }
    mtProtocol = protocol;

    // The two formats count flow in different units
    mtResetFlowSums();

    mspPeriodUs = 0.0f;
    mspPeriodSamples = 0;
    mspPeriodPollUs = 0;
    mspPollFlowFrames = 0;
}

static void mtHandleRangeSensor(const uint8_t *payload) {
    const timeUs_t currentTimeUs = micros();

    const uint32_t distanceMm = mtReadU32(&payload[4]);
    const bool distanceValid = (payload[10] == MICOLINK_STATUS_OK)
                               && (distanceMm > 0)
                               && (distanceMm <= (uint32_t)deviceConf->maxRangeCm * 10);

    rfSensorData.distanceMm = distanceValid ? (int32_t)distanceMm : -1;
    rfSensorData.timestampUs = currentTimeUs;
    hasRFNewData = true;

    flowLatestUs = currentTimeUs;
    flowPackets++;

    // An unusable frame contributes nothing rather than a zero, which would
    // otherwise be averaged in as though the craft had stopped moving.
    if (payload[17] == MICOLINK_STATUS_OK) {
        flowSumX += mtReadS16(&payload[12]);
        flowSumY += mtReadS16(&payload[14]);
        flowQualitySum += payload[16];
        flowFrames++;
    }
}

static void mtHandleMspRange(const uint8_t *payload) {
    const int32_t distanceMm = (int32_t)mtReadU32(&payload[1]);
    const bool distanceValid = (distanceMm > 0) && (distanceMm <= deviceConf->maxRangeCm * 10);

    rfSensorData.distanceMm = distanceValid ? distanceMm : -1;
    rfSensorData.timestampUs = micros();
    hasRFNewData = true;
}

static void mtHandleMspFlow(const uint8_t *payload) {
    const uint8_t quality = payload[0];

    flowLatestUs = micros();
    flowPackets++;
    mspPollFlowFrames++;

    // Quality 0 is a frame with no motion to report, not one with no movement
    if (quality > 0) {
        flowSumX += constrain((int32_t)mtReadU32(&payload[1]), -MT_MSP_FLOW_MAX_MOTION, MT_MSP_FLOW_MAX_MOTION);
        flowSumY += constrain((int32_t)mtReadU32(&payload[5]), -MT_MSP_FLOW_MAX_MOTION, MT_MSP_FLOW_MAX_MOTION);
        flowQualitySum += quality;
        flowFrames++;
    }
}

static void mtUpdateMspPeriod(void) {
    if (mspPollFlowFrames == 0) {
        return;
    }

    const timeUs_t nowUs = micros();
    const float periodUs = (float)cmpTimeUs(nowUs, mspPeriodPollUs) / mspPollFlowFrames;

    if (mspPeriodPollUs != 0 && periodUs >= MT_MSP_PERIOD_MIN_US && periodUs <= MT_MSP_PERIOD_MAX_US) {
        // A plain average until there are enough samples, then a slow filter
        mspPeriodSamples = MIN(mspPeriodSamples + 1, (unsigned)MT_MSP_PERIOD_SAMPLES);
        mspPeriodUs += (periodUs - mspPeriodUs) / mspPeriodSamples;
    }

    mspPeriodPollUs = nowUs;
    mspPollFlowFrames = 0;
}

static void mtHandleMicolinkFrame(void) {
    uint8_t checksum = 0;
    for (unsigned i = 0; i < mtFrameSize - 1; i++) {
        checksum += mtFrameBuf[i];
    }
    if (checksum != mtFrameBuf[mtFrameSize - 1]) {
        return;
    }

    mtLastFrameMs = millis();
    mtSetProtocol(MT_PROTOCOL_MICOLINK);

    if (mtFrameBuf[3] == MICOLINK_MSG_RANGE_SENSOR && mtFrameBuf[5] >= MICOLINK_RANGE_SENSOR_LEN) {
        mtHandleRangeSensor(&mtFrameBuf[MICOLINK_HEADER_SIZE]);
    }
}

static void mtHandleMspFrame(void) {
    const uint8_t crc = crc8_dvb_s2_update(0, &mtFrameBuf[MT_MSP_CRC_START], mtFrameSize - 1 - MT_MSP_CRC_START);
    if (crc != mtFrameBuf[mtFrameSize - 1]) {
        return;
    }

    const uint16_t function = mtFrameBuf[4] | (mtFrameBuf[5] << 8);
    const unsigned payloadLength = mtFrameSize - MT_MSP_HEADER_SIZE - 1;
    const uint8_t *payload = &mtFrameBuf[MT_MSP_HEADER_SIZE];
    const bool isRange = (function == MSP2_SENSOR_RANGEFINDER_LIDARMT && payloadLength >= MT_MSP_RANGE_LEN);
    const bool isFlow = (function == MSP2_SENSOR_OPTICALFLOW_MT && payloadLength >= MT_MSP_FLOW_LEN);

    if (!isRange && !isFlow) {
        return;
    }

    const timeMs_t nowMs = millis();
    if (mtProtocol != MT_PROTOCOL_MSP || cmp32(nowMs, mtMspLastFrameMs + MT_HEARTBEAT_SILENCE_MS) >= 0) {
        mtMspFirstFrameMs = nowMs;
    }
    mtMspLastFrameMs = nowMs;
    mtSetProtocol(MT_PROTOCOL_MSP);

    if (isRange) {
        mtHandleMspRange(payload);
    } else {
        mtHandleMspFlow(payload);
    }
}

// The first byte of a frame says which of the two formats it is in.
static void mtParseByte(uint8_t c) {
    if (mtFramePos == 0) {
        if (c != MICOLINK_HEAD && c != MT_MSP_HEAD) {
            return;  // hunting for a frame head
        }
        mtFrameSize = 0;  // not known until the header is in
    }

    mtFrameBuf[mtFramePos++] = c;

    const bool isMsp = (mtFrameBuf[0] == MT_MSP_HEAD);

    if (isMsp && ((mtFramePos == 2 && c != 'X') || (mtFramePos == 3 && c != '<'))) {
        mtFramePos = 0;
        return;
    }

    if (mtFramePos == (isMsp ? MT_MSP_HEADER_SIZE : MICOLINK_HEADER_SIZE)) {
        const unsigned payloadLength = isMsp ? (mtFrameBuf[6] | (mtFrameBuf[7] << 8)) : mtFrameBuf[5];
        if (payloadLength > (isMsp ? MT_MSP_MAX_PAYLOAD : MICOLINK_MAX_PAYLOAD)) {
            mtFramePos = 0;  // longer than anything read here, so not a head
            return;
        }
        mtFrameSize = mtFramePos + payloadLength + 1;
    }

    if (mtFrameSize == 0 || mtFramePos < mtFrameSize) {
        return;
    }
    mtFramePos = 0;

    if (isMsp) {
        mtHandleMspFrame();
    } else {
        mtHandleMicolinkFrame();
    }
}

static bool mtHeartbeatDue(void) {
    const timeMs_t nowMs = millis();

    if (cmp32(nowMs, mtLastFrameMs + MT_HEARTBEAT_SILENCE_MS) < 0) {
        return false;  // already streaming Micolink
    }

    const bool mspStreaming = (mtProtocol == MT_PROTOCOL_MSP)
                              && cmp32(nowMs, mtMspLastFrameMs + MT_HEARTBEAT_SILENCE_MS) < 0;

    return !mspStreaming || cmp32(nowMs, mtMspFirstFrameMs + MT_HEARTBEAT_MSP_BURST_MS) < 0;
}

/*
 * Drain whatever the module has sent.
 *
 * Both halves of the module arrive on the one UART, so whichever of the two
 * tasks runs first reads for both.  Taking the whole buffer each time is what
 * keeps this independent of how often that happens.
 */
static void mtPoll(void) {
    if (!mtSerialPort) {
        return;
    }

    while (serialRxBytesWaiting(mtSerialPort)) {
        mtParseByte(serialRead(mtSerialPort));
    }

    mtUpdateMspPeriod();

    if (mtHeartbeatDue()) {
        mtSendHeartbeat();
    }
}

/*
 * Both halves are the one module on the one UART, so whichever is detected
 * first opens the port and the other reuses it: openSerialPort() rejects a port
 * already in use and would otherwise clear the handle.
 */
static bool mtOpenPort(serialPortIdentifier_e identifier) {
    if (mtSerialPort) {
        return true;
    }

    if (identifier == SERIAL_PORT_NONE) {
        return false;
    }

    mtSerialPort = openSerialPort(identifier, FUNCTION_LIDAR, NULL, NULL,
                                  MT_BAUDRATE, MODE_RXTX, SERIAL_NOT_INVERTED);
    if (!mtSerialPort) {
        return false;
    }

    mtLastFrameMs = millis() - MT_HEARTBEAT_SILENCE_MS;  // ask straight away

    return true;
}

static void mtRangefinderInit(rangefinderDev_t * dev) {
    UNUSED(dev);
}

static void mtRangefinderUpdate(rangefinderDev_t * dev) {
    UNUSED(dev);

    mtPoll();
}

static int32_t mtRangefinderGetDistance(rangefinderDev_t * dev) {
    UNUSED(dev);
    if (hasRFNewData) {
        hasRFNewData = false;
        return (rfSensorData.distanceMm >= 0) ? (rfSensorData.distanceMm / 10) : RANGEFINDER_OUT_OF_RANGE;
    } else {
        return RANGEFINDER_NO_NEW_DATA;
    }
}

bool mtRangefinderDetect(rangefinderDev_t * dev, rangefinderType_e mtRangefinderToUse) {
    deviceConf = getMTRangefinderDeviceConf(mtRangefinderToUse);
    if (!deviceConf) {
        return false;
    }

    if (!mtOpenPort((serialPortIdentifier_e)rangefinderConfig()->rangefinder_uart)) {
        return false;
    }

    dev->delayMs    = deviceConf->delayMs;
    dev->maxRangeCm = deviceConf->maxRangeCm;

    dev->detectionConeDeciDegrees = RANGEFINDER_MT_DETECTION_CONE_DECIDEGREES;
    dev->detectionConeExtendedDeciDegrees = RANGEFINDER_MT_DETECTION_CONE_DECIDEGREES;

    dev->init   = &mtRangefinderInit;
    dev->update = &mtRangefinderUpdate;
    dev->read   = &mtRangefinderGetDistance;
    return true;
}

static void mtOpticalflowPublish(void);

static void mtOpticalflowInit(opticalflowDev_t * dev) {
    UNUSED(dev);

    mtSetProtocol(MT_PROTOCOL_NONE);
    mtResetFlowSums();
    flowLatestUs = micros();
    opticalflowSensorData.timeStampUs = flowLatestUs;
}

// Called once per flow task cycle, immediately before the data is read.
static void mtOpticalflowUpdate(opticalflowDev_t * dev) {
    mtPoll();
    dev->gyroDelayUs = (mtProtocol == MT_PROTOCOL_MSP) ? MT_MSP_OPFLOW_GYRO_DELAY_US : MT_OPFLOW_GYRO_DELAY_US;
    mtOpticalflowPublish();
}

static void mtOpticalflowGetData(opticalflowDev_t * dev, opticalflowData_t * result) {
    UNUSED(dev);
    *result = opticalflowSensorData;
}

bool mtOpticalflowDetect(opticalflowDev_t * dev, rangefinderType_e mtRangefinderToUse) {
    deviceConf = getMTRangefinderDeviceConf(mtRangefinderToUse);
    if (!deviceConf) {
        return false;
    }

    if (!mtOpenPort((serialPortIdentifier_e)opticalflowConfig()->opticalflow_uart)) {
        return false;
    }

    dev->delayMs = deviceConf->delayMs;
    dev->minRangeCm = MT_OPTICALFLOW_MIN_RANGE / 10;
    dev->minQualityThreshold = MT_OPFLOW_MIN_QUALITY_THRESHOLD;
    dev->gyroDelayUs = MT_OPFLOW_GYRO_DELAY_US;

    dev->init   = &mtOpticalflowInit;
    dev->update = &mtOpticalflowUpdate;
    dev->read   = &mtOpticalflowGetData;

    return true;
}

static void mtOpticalflowPublish(void) {
    if (flowPackets == 0) {
        return;  // nothing arrived; the previous sample and its timestamp stand
    }

    const timeUs_t windowEndUs = flowLatestUs;
    // Elapsed time does not scale the flow, so it serves only as a staleness
    // guard.
    const float dt_s = (float)cmp32(windowEndUs, opticalflowSensorData.timeStampUs) / 1e6f;

    const bool dtValid = (dt_s > 0.0f && dt_s < 1.0f);
    const bool isMsp = (mtProtocol == MT_PROTOCOL_MSP);
    // MSP flow cannot be turned into a rate before the frame period is known
    const bool flowValid = (flowFrames > 0) && (!isMsp || mspPeriodUs > 0.0f);
    // In Micolink the range travels in the same frame as the flow, so it always
    // describes the moment the flow was measured.  In MSP it has to be recent.
    const bool rangeFresh = !isMsp || cmpTimeUs(windowEndUs, rfSensorData.timestampUs) < MT_MSP_RANGE_MAX_AGE_US;
    const bool rangeValid = rangeFresh && (rfSensorData.distanceMm >= MT_OPTICALFLOW_MIN_RANGE);

    opticalflowSensorData.timeStampUs = windowEndUs;
    opticalflowSensorData.flowDtValid = dtValid;
    opticalflowSensorData.rangeValid  = rangeValid;
    opticalflowSensorData.flowValid   = dtValid && flowValid;

    if (dtValid && flowValid) {
        const float unitsPerRadS = isMsp ? (MT_MSP_FLOW_UNITS_PER_RAD * mspPeriodUs / 1e6f) : MT_FLOW_CM_S_PER_RAD_S;

        opticalflowSensorData.flowRate.x = (float)flowSumX / flowFrames / unitsPerRadS;
        opticalflowSensorData.flowRate.y = (float)flowSumY / flowFrames / unitsPerRadS;
        opticalflowSensorData.quality    = (flowQualitySum / flowFrames) * 100 / 255;
    } else {
        opticalflowSensorData.flowRate.x = 0;
        opticalflowSensorData.flowRate.y = 0;
        opticalflowSensorData.quality    = 0;
    }

    if (!rangeValid) {
        opticalflowSensorData.quality = OPTICALFLOW_OUT_OF_RANGE;
    }

    mtResetFlowSums();
}

#endif // USE_RANGEFINDER_MT
