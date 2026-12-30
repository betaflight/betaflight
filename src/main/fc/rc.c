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
#include <stdlib.h>
#include <math.h>

#include "platform.h"

#include "build/debug.h"

#include "common/utils.h"
#include "common/vector.h"

#include "config/config.h"
#include "config/feature.h"

#include "fc/controlrate_profile.h"
#include "fc/core.h"
#include "fc/rc.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "flight/autopilot.h"
#include "flight/failsafe.h"
#include "flight/imu.h"
#include "flight/gps_rescue.h"
#include "flight/pid.h"
#include "flight/pid_init.h"

#include "pg/autopilot.h"

#include "pg/rx.h"

#include "rx/rx.h"

#include "sensors/battery.h"
#include "sensors/gyro.h"

#include "rc.h"

#define RX_INTERVAL_MIN_US     800 // 0.800ms to fit 1kHz without an issue often 1khz rc comes in at 880us or so
#define RX_INTERVAL_MAX_US   65500 // 65.5ms or 15.26hz
#define RX_INTERVAL_MEDIAN_COUNT 7

typedef float (applyRatesFn)(const int axis, float rcCommandf, const float rcCommandfAbs);
// note that rcCommand[] is an external float

STATIC_UNIT_TESTED float rawSetpoint[XYZ_AXIS_COUNT];

static float setpointRate[3], rcDeflection[3], rcDeflectionAbs[3]; // deflection range -1 to 1
static float maxRcDeflectionAbs;

static bool reverseMotors = false;
static applyRatesFn *applyRates;

static uint16_t currentRxIntervalUs;  // packet interval in microseconds, constrained to above range
static uint16_t previousRxIntervalUs; // previous packet interval in microseconds
static float currentRxRateHz;         // packet interval in Hz, constrained as above
static float smoothedRxRateHz = 100.0f;

static bool isRxDataNew = false;
static bool isRxRateValid = false;
static bool areSmoothingCutoffsPending = true;
static bool yawFromAutopilot = false;

enum {
    ROLL_FLAG = 1 << ROLL,
    PITCH_FLAG = 1 << PITCH,
    YAW_FLAG = 1 << YAW,
    THROTTLE_FLAG = 1 << THROTTLE,
};

#ifdef USE_FEEDFORWARD
static feedforwardData_t feedforwardData;

static float feedforwardSmoothed[3];
static float feedforwardRaw[3];
static uint16_t feedforwardAveraging;
typedef struct laggedMovingAverageCombined_s {
    laggedMovingAverage_t filter;
    float buf[4];
} laggedMovingAverageCombined_t;
laggedMovingAverageCombined_t  feedforwardDeltaAvg[XYZ_AXIS_COUNT];

static pt1Filter_t feedforwardYawHoldLpf;

float getFeedforward(int axis)
{
#ifdef USE_RC_SMOOTHING_FILTER
    return rxConfig()->rc_smoothing ? feedforwardSmoothed[axis] : feedforwardRaw[axis];
#else
    return feedforwardRaw[axis];
#endif
}
#endif // USE_FEEDFORWARD
#ifdef USE_RC_SMOOTHING_FILTER
static FAST_DATA_ZERO_INIT rcSmoothingFilter_t rcSmoothingData;
static float rcDeflectionSmoothed[3];
#endif // USE_RC_SMOOTHING_FILTER

float getSetpointRate(int axis)
{
#ifdef USE_RC_SMOOTHING_FILTER
    return rxConfig()->rc_smoothing ? setpointRate[axis] : rawSetpoint[axis];
#else
    return rawSetpoint[axis];
#endif
}

static float maxRcRate[3];
float getMaxRcRate(int axis)
{
    return maxRcRate[axis];
}

float getRcDeflection(int axis)
{
#ifdef USE_RC_SMOOTHING_FILTER
    return rxConfig()->rc_smoothing ? rcDeflectionSmoothed[axis] : rcDeflection[axis];
#else
    return rcDeflection[axis];
#endif
}

float getRcDeflectionRaw(int axis)
{
    return rcDeflection[axis];
}

float getRcDeflectionAbs(int axis)
{
    return rcDeflectionAbs[axis];
}

bool isYawFromAutopilot(void)
{
    return yawFromAutopilot;
}

float getMaxRcDeflectionAbs(void)
{
    return maxRcDeflectionAbs;
}

#ifndef THROTTLE_LOOKUP_LENGTH
# define THROTTLE_LOOKUP_LENGTH 12
#endif
static float lookupThrottleRC[THROTTLE_LOOKUP_LENGTH];    // lookup table for expo & mid THROTTLE

static float rcLookupThrottle(float throttle)
{
    const float scaled = constrainf(throttle, 0.0f, 1.0f) * (THROTTLE_LOOKUP_LENGTH - 1);
    const int index = MIN((int)scaled, THROTTLE_LOOKUP_LENGTH - 2);

    return lookupThrottleRC[index] + (scaled - index) * (lookupThrottleRC[index + 1] - lookupThrottleRC[index]);
}

#define SETPOINT_RATE_LIMIT_MIN -1998.0f
#define SETPOINT_RATE_LIMIT_MAX 1998.0f
STATIC_ASSERT(CONTROL_RATE_CONFIG_RATE_LIMIT_MAX <= (uint16_t)SETPOINT_RATE_LIMIT_MAX, CONTROL_RATE_CONFIG_RATE_LIMIT_MAX_too_large);

#define RC_RATE_INCREMENTAL 14.54f

static float applyBetaflightRates(const int axis, float rcCommandf, const float rcCommandfAbs)
{
    if (currentControlRateProfile->rcExpo[axis]) {
        const float expof = currentControlRateProfile->rcExpo[axis] / 100.0f;
        rcCommandf = rcCommandf * power3(rcCommandfAbs) * expof + rcCommandf * (1 - expof);
    }

    float rcRate = currentControlRateProfile->rcRates[axis] / 100.0f;
    if (rcRate > 2.0f) {
        rcRate += RC_RATE_INCREMENTAL * (rcRate - 2.0f);
    }
    float angleRate = 200.0f * rcRate * rcCommandf;
    if (currentControlRateProfile->rates[axis]) {
        const float rcSuperfactor = 1.0f / (constrainf(1.0f - (rcCommandfAbs * (currentControlRateProfile->rates[axis] / 100.0f)), 0.01f, 1.00f));
        angleRate *= rcSuperfactor;
    }

    return angleRate;
}

static float applyRaceFlightRates(const int axis, float rcCommandf, const float rcCommandfAbs)
{
    // -1.0 to 1.0 ranged and curved
    rcCommandf = ((1.0f + 0.01f * currentControlRateProfile->rcExpo[axis] * (rcCommandf * rcCommandf - 1.0f)) * rcCommandf);
    // convert to -2000 to 2000 range using acro+ modifier
    float angleRate = 10.0f * currentControlRateProfile->rcRates[axis] * rcCommandf;
    angleRate = angleRate * (1 + rcCommandfAbs * (float)currentControlRateProfile->rates[axis] * 0.01f);

    return angleRate;
}

static float applyKissRates(const int axis, float rcCommandf, const float rcCommandfAbs)
{
    const float rcCurvef = currentControlRateProfile->rcExpo[axis] / 100.0f;

    float kissRpyUseRates = 1.0f / (constrainf(1.0f - (rcCommandfAbs * (currentControlRateProfile->rates[axis] / 100.0f)), 0.01f, 1.00f));
    float kissRcCommandf = (power3(rcCommandf) * rcCurvef + rcCommandf * (1 - rcCurvef)) * (currentControlRateProfile->rcRates[axis] / 1000.0f);
    float kissAngle = constrainf(((2000.0f * kissRpyUseRates) * kissRcCommandf), SETPOINT_RATE_LIMIT_MIN, SETPOINT_RATE_LIMIT_MAX);

    return kissAngle;
}

static float applyActualRates(const int axis, float rcCommandf, const float rcCommandfAbs)
{
    float expof = currentControlRateProfile->rcExpo[axis] / 100.0f;
    expof = rcCommandfAbs * (power5(rcCommandf) * expof + rcCommandf * (1 - expof));

    const float centerSensitivity = currentControlRateProfile->rcRates[axis] * 10.0f;
    const float stickMovement = MAX(0, currentControlRateProfile->rates[axis] * 10.0f - centerSensitivity);
    const float angleRate = rcCommandf * centerSensitivity + stickMovement * expof;

    return angleRate;
}

static float applyQuickRates(const int axis, float rcCommandf, const float rcCommandfAbs)
{
    const uint16_t rcRate = currentControlRateProfile->rcRates[axis] * 2;
    const uint16_t maxDPS = MAX(currentControlRateProfile->rates[axis] * 10, rcRate);
    const float expof = currentControlRateProfile->rcExpo[axis] / 100.0f;
    const float superFactorConfig = ((float)maxDPS / rcRate - 1) / ((float)maxDPS / rcRate);

    float curve;
    float superFactor;
    float angleRate;

    if (currentControlRateProfile->quickRatesRcExpo) {
        curve = power3(rcCommandf) * expof + rcCommandf * (1 - expof);
        superFactor = 1.0f / (constrainf(1.0f - (rcCommandfAbs * superFactorConfig), 0.01f, 1.00f));
        angleRate = constrainf(curve * rcRate * superFactor, SETPOINT_RATE_LIMIT_MIN, SETPOINT_RATE_LIMIT_MAX);
    } else {
        curve = power3(rcCommandfAbs) * expof + rcCommandfAbs * (1 - expof);
        superFactor = 1.0f / (constrainf(1.0f - (curve * superFactorConfig), 0.01f, 1.00f));
        angleRate = constrainf(rcCommandf * rcRate * superFactor, SETPOINT_RATE_LIMIT_MIN, SETPOINT_RATE_LIMIT_MAX);
    }

    return angleRate;
}

STATIC_UNIT_TESTED void scaleRawSetpointToFpvCamAngle(void)
{
    //recalculate sin/cos only when rxConfig()->fpvCamAngleDegrees changed
    static int16_t lastFpvCamAngleDegrees = -1;
    static float cosFactor = 1.0f;
    static float sinFactor = 0.0f;

    if (lastFpvCamAngleDegrees != rxConfig()->fpvCamAngleDegrees) {
        lastFpvCamAngleDegrees = rxConfig()->fpvCamAngleDegrees;
        sincosf_approx(DEGREES_TO_RADIANS(rxConfig()->fpvCamAngleDegrees), &sinFactor, &cosFactor);
    }

    float roll = rawSetpoint[ROLL];
    float yaw = rawSetpoint[YAW];
    rawSetpoint[ROLL] = constrainf(roll * cosFactor -  yaw * sinFactor, SETPOINT_RATE_LIMIT_MIN, SETPOINT_RATE_LIMIT_MAX);
    rawSetpoint[YAW]  = constrainf(yaw  * cosFactor + roll * sinFactor, SETPOINT_RATE_LIMIT_MIN, SETPOINT_RATE_LIMIT_MAX);
}

void updateRcRefreshRate(timeUs_t currentTimeUs, bool rxReceivingSignal)
{
    // this function runs from processRx in core.c
    // rxReceivingSignal is true:
    // - every time a new frame is detected,
    // - if we stop getting data, at the expiry of RXLOSS_TRIGGER_INTERVAL since the last good frame
    // - if that interval is exceeded and still no data, every RX_FRAME_RECHECK_INTERVAL, until a new frame is detected
    static timeUs_t lastRxTimeUs = 0;
    timeDelta_t delta = 0;

    if (rxReceivingSignal) { // true while receiving data and until RXLOSS_TRIGGER_INTERVAL expires, otherwise false
        previousRxIntervalUs = currentRxIntervalUs;
        // use driver rx time if available, current time otherwise
        const timeUs_t rxTime = rxRuntimeState.lastRcFrameTimeUs ? rxRuntimeState.lastRcFrameTimeUs : currentTimeUs;

        if (lastRxTimeUs) {  // report delta only if previous time is available
            delta = cmpTimeUs(rxTime, lastRxTimeUs);
        }
        lastRxTimeUs = rxTime;
        DEBUG_SET(DEBUG_RX_TIMING, 1, rxTime / 100);  //!< Frame Timestamp [unit:0.1ms]
    } else {
        if (lastRxTimeUs) {
            // no packet received, use current time for delta
            delta = cmpTimeUs(currentTimeUs, lastRxTimeUs);
        }
    }

    // constrain to a frequency range no lower than about 15Hz and up to about 1000Hz
    // these intervals and rates will be used for RCSmoothing, Feedforward, etc.
    currentRxIntervalUs = constrain(delta, RX_INTERVAL_MIN_US, RX_INTERVAL_MAX_US);
    currentRxRateHz = 1e6f / currentRxIntervalUs;
    isRxRateValid = delta == currentRxIntervalUs; // delta is not constrained, therefore not outside limits

    DEBUG_SET(DEBUG_RX_TIMING, 0, MIN(delta / 10, INT16_MAX));                //!< Frame Interval [unit:0.01ms]
    DEBUG_SET(DEBUG_RX_TIMING, 2, isRxRateValid);                             //!< Frame Interval Within Limits
    DEBUG_SET(DEBUG_RX_TIMING, 3, MIN(currentRxIntervalUs / 10, INT16_MAX));  //!< Constrained Frame Interval [unit:0.01ms]
    DEBUG_SET(DEBUG_RX_TIMING, 4, lrintf(currentRxRateHz));                   //!< Current RX Rate [unit:Hz]
    // temporary debugs
#ifdef USE_RX_LINK_QUALITY_INFO
    DEBUG_SET(DEBUG_RX_TIMING, 6, rxGetLinkQualityPercent());  //!< Link Quality [unit:%]
#endif
    DEBUG_SET(DEBUG_RX_TIMING, 7, isRxReceivingSignal());       //!< Receiving Signal
    DEBUG_SET(DEBUG_RC_SMOOTHING, 0, lrintf(currentRxRateHz));  //!< Current RX Rate [unit:Hz]
}

// currently only used in the CLI
float getCurrentRxRateHz(void)
{
    return smoothedRxRateHz;
}

bool getRxRateValid(void)
{
    return isRxRateValid;
}

#ifdef USE_RC_SMOOTHING_FILTER

// Initialize or update the filters base on either the manually selected cutoff, or
// the auto-calculated cutoff frequency based on detected rx frame rate.
static FAST_CODE_NOINLINE void rcSmoothingSetFilterCutoffs(rcSmoothingFilter_t *smoothingData)
{
    // Calculate RC smoothing cutoffs from either manual settings or auto-calculated from Rx link frequency
    const float minCutoffHz = 15.0f; // don't let any RC smoothing filter cutoff go below 15Hz
    const float dT = targetPidLooptime * 1e-6f;

    // Calculate setpoint cutoff (auto if setting is 0, otherwise use manual value)
    smoothingData->setpointCutoffFrequency = smoothingData->setpointCutoffSetting == 0
        ? MAX(minCutoffHz, smoothedRxRateHz * smoothingData->autoSmoothnessFactorSetpoint)
        : smoothingData->setpointCutoffSetting;

    // Calculate throttle cutoff (auto if setting is 0, otherwise use manual value)
    smoothingData->throttleCutoffFrequency = smoothingData->throttleCutoffSetting == 0
        ? MAX(minCutoffHz, smoothedRxRateHz * smoothingData->autoSmoothnessFactorThrottle)
        : smoothingData->throttleCutoffSetting;

    // Always update all filters with their respective cutoffs
    const float pt3K_SP = pt3FilterGain(smoothingData->setpointCutoffFrequency, dT);
    const float pt3K_Thr = pt3FilterGain(smoothingData->throttleCutoffFrequency, dT);

    // Update setpoint and feedforward filters
    for (int i = FD_ROLL; i <= FD_YAW; i++) {
        pt3FilterUpdateCutoff(&smoothingData->filterSetpoint[i], pt3K_SP);
        pt3FilterUpdateCutoff(&smoothingData->filterFeedforward[i], pt3K_SP);
    }

    // Update throttle filter with its own cutoff
    pt3FilterUpdateCutoff(&smoothingData->filterSetpoint[THROTTLE], pt3K_Thr);

    // Update RC deflection filters with setpoint cutoff
    for (int i = FD_ROLL; i <= FD_PITCH; i++) {
        pt3FilterUpdateCutoff(&smoothingData->filterRcDeflection[i], pt3K_SP);
    }

    DEBUG_SET(DEBUG_RC_SMOOTHING, 2, smoothingData->setpointCutoffFrequency);  //!< Setpoint Cutoff [unit:Hz]
    DEBUG_SET(DEBUG_RC_SMOOTHING, 3, smoothingData->throttleCutoffFrequency);  //!< Throttle Cutoff [unit:Hz]
    DEBUG_SET(DEBUG_RC_SMOOTHING, 1, lrintf(smoothedRxRateHz));                //!< Smoothed RX Rate For Cutoffs [unit:Hz]
}

#ifdef USE_FEEDFORWARD
static FAST_CODE_NOINLINE void updateFeedforwardFilters(const pidRuntime_t *pid) {
    float pt1K = pt1FilterGainFromDelay(pid->feedforwardSmoothFactor, 1.0f / smoothedRxRateHz);
    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        pt1FilterUpdateCutoff(&feedforwardData.filterSetpointSpeed[axis], pt1K);
        pt1FilterUpdateCutoff(&feedforwardData.filterSetpointDelta[axis], pt1K);
    }
    DEBUG_SET(DEBUG_FEEDFORWARD_LIMIT, 6, lrintf(pt1K * 1000.0f));    //!< Feedforward Filter Gain [unit:0.001]
    DEBUG_SET(DEBUG_RC_SMOOTHING, 4, lrintf(pt1K * 1000.0f));         //!< Feedforward Filter Gain [unit:0.001]
    DEBUG_SET(DEBUG_FEEDFORWARD_LIMIT, 7, lrintf(smoothedRxRateHz));  //!< Smoothed RX Rate [unit:Hz]
}
#endif

static FAST_CODE void processRcSmoothingFilter(void)
{
    static FAST_DATA_ZERO_INIT float rxDataToSmooth[4];

    if (isRxDataNew) {
        // Get new values to be smoothed
        for (int i = 0; i < PRIMARY_CHANNEL_COUNT; i++) {
            rxDataToSmooth[i] = i == THROTTLE ? rcCommand[i] : rawSetpoint[i];
            DEBUG_SET(DEBUG_RC_INTERPOLATION, i, i < THROTTLE
                ? lrintf(rxDataToSmooth[i])
                : lrintf(rxDataToSmooth[i] * 1000.0f));  //!< [index:0..3] Smoothing Input ({roll|pitch|yaw|throttle})
        }
    }

    if (!rxConfig()->rc_smoothing) {
        return;
    }

    // Apply smoothing filters when RC smoothing is enabled
    for (int i = 0; i < PRIMARY_CHANNEL_COUNT; i++) {
        float *dst = i == THROTTLE ? &rcCommand[i] : &setpointRate[i];
        *dst = pt3FilterApply(&rcSmoothingData.filterSetpoint[i], rxDataToSmooth[i]);
    }
    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        feedforwardSmoothed[axis] = pt3FilterApply(&rcSmoothingData.filterFeedforward[axis], feedforwardRaw[axis]);
        // Horizon mode smoothing of rcDeflection on pitch and roll to provide a smooth angle element
        rcDeflectionSmoothed[axis] = FLIGHT_MODE(HORIZON_MODE) && axis < FD_YAW
            ? pt3FilterApply(&rcSmoothingData.filterRcDeflection[axis], rcDeflection[axis])
            : rcDeflection[axis];
    }
}
#endif // USE_RC_SMOOTHING_FILTER

#ifdef USE_FEEDFORWARD
static FAST_CODE_NOINLINE void calculateFeedforward(const pidRuntime_t *pid, flight_dynamics_index_t axis)
{
    const float rxInterval = currentRxIntervalUs * 1e-6f; // seconds
    const float rcCommandDelta = rcCommand[axis] - feedforwardData.prevRcCommand[axis];
    float rcCommandDeltaAbs = fabsf(rcCommandDelta);
    const bool isDuplicate = rcCommandDeltaAbs == 0;
    const float setpoint = rawSetpoint[axis];
    const float setpointDelta = setpoint - feedforwardData.prevSetpoint[axis];

    feedforwardData.prevRcCommand[axis] = rcCommand[axis];
    feedforwardData.prevSetpoint[axis] = setpoint;

    float rxRate = currentRxRateHz;

    float setpointSpeed = 0.0f;
    float setpointSpeedUnsmoothed = 0.0f;
    float setpointSpeedDelta = 0.0f;
    float feedforward = 0.0f;

    if (pid->feedforwardInterpolate) {
        // for Rx links which send frequent duplicate data packets, sometimes on one axis, use a per-axis duplicate test
        float prevRxInterval = feedforwardData.prevRxInterval[axis];
        // extrapolate setpointSpeed when a duplicate is detected, to minimise steps in feedforward
        if (!isDuplicate) {
            // movement!
            // but, if the packet before this was also a duplicate,
            // calculate setpointSpeed over the last two intervals
            if (feedforwardData.isPrevPacketDuplicate[axis]) {
                // Adjust rxRate if previous packet was duplicate
                rxRate = 1.0f / (rxInterval + prevRxInterval);
            }
            setpointSpeed = setpointDelta * rxRate;
        } else {
            // no movement
            if (!feedforwardData.isPrevPacketDuplicate[axis]) {
                // extrapolate a replacement setpointSpeed value for the first duplicate after normal movement
                // but not when about to hit max deflection
                if (fabsf(setpoint) < 0.90f * maxRcRate[axis]) {
                    // this is a single packet duplicate, and we assume that it is of approximately normal duration
                    // hence no multiplication of prevSetpointSpeedDelta by rxInterval / prevRxInterval
                    setpointSpeed = feedforwardData.prevSetpointSpeed[axis] + feedforwardData.prevSetpointSpeedDelta[axis];
                    // pretend that there was stick movement also, to hold the same jitter value
                    rcCommandDeltaAbs = feedforwardData.prevRcCommandDeltaAbs[axis];
                }
            } else {
                // for second and all subsequent duplicates...
                // force setpoint speed to zero
                setpointSpeed = 0.0f;
                // zero the acceleration by setting previous speed to zero
                // feedforward will smoothly decay and be attenuated by the jitter reduction value for zero rcCommandDelta
                feedforwardData.prevSetpointSpeed[axis] = 0.0f;
            }
        }
        feedforwardData.prevRxInterval[axis] = rxInterval;
    } else {
        setpointSpeed = setpointDelta * currentRxRateHz;
    }
    feedforwardData.isPrevPacketDuplicate[axis] = isDuplicate;

    // Jitter attenuation factor calculation
    float jitterAttenuator = ((rcCommandDeltaAbs + feedforwardData.prevRcCommandDeltaAbs[axis]) * 0.5f + rcUsSpanToNorm(1.0f)) * pid->feedforwardJitterFactorInv;
    jitterAttenuator = MIN(jitterAttenuator, 1.0f);
    feedforwardData.prevRcCommandDeltaAbs[axis] = rcCommandDeltaAbs;

    setpointSpeedUnsmoothed = setpointSpeed;

    // Smooth the setpointSpeed value
    setpointSpeed = pt1FilterApply(&feedforwardData.filterSetpointSpeed[axis], setpointSpeed);

    // Calculate setpointDelta from smoothed setpoint speed
    setpointSpeedDelta = setpointSpeed - feedforwardData.prevSetpointSpeed[axis];
    feedforwardData.prevSetpointSpeed[axis] = setpointSpeed;

    // Smooth the setpointDelta (2nd order smoothing)
    setpointSpeedDelta = pt1FilterApply(&feedforwardData.filterSetpointDelta[axis], setpointSpeedDelta);
    feedforwardData.prevSetpointSpeedDelta[axis] = setpointSpeedDelta;

    // Calculate feedforward boost
    const float feedforwardBoost = setpointSpeedDelta * rxRate * pid->feedforwardBoostFactor;
    feedforward = setpointSpeed;

    if (axis == FD_ROLL || axis == FD_PITCH) {
        feedforward += feedforwardBoost;
        feedforward *= jitterAttenuator;
        if (pid->feedforwardMaxRateLimit && feedforward * setpoint > 0.0f) {
            const float limit = (maxRcRate[axis] - fabsf(setpoint)) * pid->feedforwardMaxRateLimit;
            feedforward = (limit > 0.0f) ? constrainf(feedforward, -limit, limit) : 0.0f;
        }
    } else {
        feedforward *= jitterAttenuator;
        const float gain = pt1FilterGainFromDelay(pid->feedforwardYawHoldTime, rxInterval);
        pt1FilterUpdateCutoff(&feedforwardYawHoldLpf, gain);
        const float setpointLpfYaw = pt1FilterApply(&feedforwardYawHoldLpf, setpoint);
        const float feedforwardYawHold = pid->feedforwardYawHoldGain * (setpoint - setpointLpfYaw);
        DEBUG_SET(DEBUG_FEEDFORWARD, 6, lrintf(feedforward * 0.01f));         //!< Yaw Feedforward Without Hold [unit:100]
        DEBUG_SET(DEBUG_FEEDFORWARD, 7, lrintf(feedforwardYawHold * 0.01f));  //!< Yaw Feedforward With Hold [unit:100]
        feedforward += feedforwardYawHold;
    }

    // Apply feedforward transition if configured
    const bool useTransition = (pid->feedforwardTransition != 0.0f) && (rcDeflectionAbs[axis] < pid->feedforwardTransition);
    if (useTransition) {
        feedforward *= rcDeflectionAbs[axis] * pid->feedforwardTransitionInv;
    }

    if ((int)axis == gyro.gyroDebugAxis) {
        DEBUG_SET(DEBUG_FEEDFORWARD, 0, lrintf(setpoint));                                        //!< Setpoint (dbg-axis) [unit:dps]
        DEBUG_SET(DEBUG_FEEDFORWARD, 1, lrintf(setpointSpeed * 0.01f));                           //!< Setpoint Speed (dbg-axis) [unit:100dps2]
        DEBUG_SET(DEBUG_FEEDFORWARD, 2, lrintf(feedforwardBoost * 0.01f));                        //!< Feedforward Boost (dbg-axis) [unit:100]
        DEBUG_SET(DEBUG_FEEDFORWARD, 3, lrintf(rcCommandDeltaAbs * 1000.0f));                     //!< RC Command Delta (dbg-axis) [unit:0.001]
        DEBUG_SET(DEBUG_FEEDFORWARD, 4, lrintf(jitterAttenuator * 100.0f));                       //!< Jitter Attenuator (dbg-axis) [unit:%]
        DEBUG_SET(DEBUG_FEEDFORWARD, 5, (int16_t)(feedforwardData.isPrevPacketDuplicate[axis]));  //!< Duplicate Packet (dbg-axis)
        // 6 and 7 used for feedforward yaw hold logging

        DEBUG_SET(DEBUG_FEEDFORWARD_LIMIT, 0, lrintf(jitterAttenuator * 100.0f));        //!< Jitter Attenuation [unit:%]
        DEBUG_SET(DEBUG_FEEDFORWARD_LIMIT, 1, lrintf(maxRcRate[axis]));                  //!< Max Setpoint Rate (dbg-axis) [unit:dps]
        DEBUG_SET(DEBUG_FEEDFORWARD_LIMIT, 2, lrintf(setpoint));                         //!< Setpoint Unsmoothed (dbg-axis) [unit:dps]
        DEBUG_SET(DEBUG_FEEDFORWARD_LIMIT, 3, lrintf(feedforward * 0.01f));              //!< Feedforward Unsmoothed (dbg-axis) [unit:100]
        DEBUG_SET(DEBUG_FEEDFORWARD_LIMIT, 4, lrintf(setpointSpeedUnsmoothed * 0.01f));  //!< Setpoint Speed Unsmoothed (dbg-axis) [unit:100dps2]
        // compare with debug 4 to check feedforward smoothing
        DEBUG_SET(DEBUG_FEEDFORWARD_LIMIT, 5, lrintf(setpointSpeed * 0.01f));            //!< Setpoint Speed Smoothed (dbg-axis) [unit:100dps2]
        // 6 for feedforward pt1K, 7 for smoothedRxRateHz
    }

    // Final smoothing if configured
    if (feedforwardAveraging) {
        feedforward = laggedMovingAverageUpdate(&feedforwardDeltaAvg[axis].filter, feedforward);
    }

    feedforwardRaw[axis] = feedforward;
}
#endif // USE_FEEDFORWARD

// Links that skip a packet slot for telemetry (ELRS 1:4 gives 6.7, 6.7, 13.3ms) never produce
// three consecutive similar intervals, so the rate is taken from the median of recent intervals.
static float medianRxRateHz(void)
{
    static int32_t intervalsUs[RX_INTERVAL_MEDIAN_COUNT];
    static unsigned index;

    if (intervalsUs[index] == 0) {
        for (unsigned i = 0; i < RX_INTERVAL_MEDIAN_COUNT; i++) {
            intervalsUs[i] = currentRxIntervalUs;
        }
    }
    intervalsUs[index] = currentRxIntervalUs;
    index = (index + 1) % RX_INTERVAL_MEDIAN_COUNT;

    return 1e6f / quickMedianFilter7(intervalsUs);
}

bool shouldUpdateSmoothing(void)
{
    static int validCount = 0;
    static int outlierCount = 0;
    static const float smoothingFactor = 0.1f;       // Low pass smoothing factor to smooth valid RxRate values
    static int8_t prevOutlierSign = 0;               // -1 for negative, +1 for positive

    if (isRxReceivingSignal() && isRxRateValid) {
        const float rxRateHz = medianRxRateHz();
        const float deltaRateHz = rxRateHz - smoothedRxRateHz;
        bool isOutlier = fabsf(deltaRateHz) > (smoothedRxRateHz * 0.2f);

        if (isOutlier) {
            const int8_t currentSign = (deltaRateHz < 0.0f) ? -1 : 1;
            if (outlierCount == 0) {
                prevOutlierSign = currentSign;
                outlierCount++;
            } else {
                if (currentSign != prevOutlierSign) {
                    // Reset outlier count if outlier sign reverses, as often happens at 1000Hz
                    // with a true change, all new packet delta will have the same sign.
                    outlierCount = 0;
                    prevOutlierSign = currentSign;
                } else {
                    outlierCount++;
                }
            }
            validCount = 0;
        } else {
            // First-order smoothing toward new value for non-outliers
            smoothedRxRateHz += smoothingFactor * deltaRateHz;
            validCount++;
            outlierCount = 0;
        }

        DEBUG_SET(DEBUG_RC_SMOOTHING, 6, outlierCount);  //!< Outlier Count
        DEBUG_SET(DEBUG_RC_SMOOTHING, 7, validCount);    //!< Valid Sample Count

        if (validCount >= 3) {
            validCount = 0;
            // indicate that filter cutoffs should be updated to smoothedRxRateHz
            return true;
        }
        if (outlierCount >= 3) {
            // Link rate likely changed — snap smoothing accumulator to current value
            smoothedRxRateHz = rxRateHz;
            outlierCount = 0;
        }
    } else {
        // Signal lost or invalid widths, reset counts, but hold last stable and smoothed values
        validCount = 0;
        outlierCount = 0;
        DEBUG_SET(DEBUG_RC_SMOOTHING, 6, outlierCount);  //!< Outlier Count
        DEBUG_SET(DEBUG_RC_SMOOTHING, 7, validCount);    //!< Valid Sample Count
    }
    return false;
}

#if ENABLE_PSAS
static float unlimitedSetpoint[XYZ_AXIS_COUNT];

float getStickDeflectionWithCurves(int axis)
{
    return unlimitedSetpoint[axis] / MAX(getMaxRcRate(axis), 1.0f);
}

STATIC_UNIT_TESTED float computeUnlimitedSetpoint(int axis, float angleRate)
{
    // PSAS mixes the pilot yaw stick, also while the autopilot sets the yaw rate.
    // rcDeflection is zeroed under autopilot, so use rcCommand directly for yaw.
    if (axis == FD_YAW && yawFromAutopilot) {
        const float rcCommandf = rcCommand[axis];
        return applyRates(axis, rcCommandf, fabsf(rcCommandf));
    }
    return angleRate;
}

STATIC_UNIT_TESTED __attribute__((unused)) void setYawFromAutopilotForTest(bool value)
{
    yawFromAutopilot = value;
}

STATIC_UNIT_TESTED __attribute__((unused)) void setApplyRatesForTest(float (*fn)(const int axis, float rcCommandf, float rcCommandfAbs))
{
    applyRates = fn;
}

static void refreshUnlimitedSetpoint(void)
{
    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        // No new RC data: derive angleRate from the current deflection.
        // For yaw under autopilot rcDeflection is zero, so fall back to
        // rcCommand via computeUnlimitedSetpoint().
        const float rcCommandf = rcDeflection[axis];
        const float angleRate = applyRates(axis, rcCommandf, fabsf(rcCommandf));
        unlimitedSetpoint[axis] = computeUnlimitedSetpoint(axis, angleRate);
    }
}
#endif

// Signature of the rate-curve settings used to compute maxRcRate.
// Generic edits (MSP2_CLI_SETTING, CLI `set`) change the active rate profile
// without calling initRcProcessing() or the AUX adjustment paths, so the
// cached maxRcRate can go stale. Comparing this signature on each new RC
// frame lets us refresh the normalization before PSAS consumes it.
typedef struct {
    uint8_t ratesType;
    uint8_t quickRatesRcExpo;
    uint8_t rcRates[XYZ_AXIS_COUNT];
    uint8_t rates[XYZ_AXIS_COUNT];
    uint8_t rcExpo[XYZ_AXIS_COUNT];
} rateCurveSignature_t;

static rateCurveSignature_t lastRateCurveSignature;
static bool rateCurveSignatureValid = false;

static void captureRateCurveSignature(rateCurveSignature_t *sig)
{
    const controlRateConfig_t *p = currentControlRateProfile;
    sig->ratesType = (uint8_t)p->rates_type;
    sig->quickRatesRcExpo = p->quickRatesRcExpo;
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        sig->rcRates[axis] = p->rcRates[axis];
        sig->rates[axis] = p->rates[axis];
        sig->rcExpo[axis] = p->rcExpo[axis];
    }
}

static bool rateCurveChanged(void)
{
    rateCurveSignature_t sig;
    captureRateCurveSignature(&sig);
    if (rateCurveSignatureValid && memcmp(&sig, &lastRateCurveSignature, sizeof(sig)) == 0) {
        return false;
    }
    return true;
}

static void selectApplyRates(void)
{
    switch (currentControlRateProfile->rates_type) {
    case RATES_TYPE_BETAFLIGHT:
    default:
        applyRates = applyBetaflightRates;
        break;
    case RATES_TYPE_RACEFLIGHT:
        applyRates = applyRaceFlightRates;
        break;
    case RATES_TYPE_KISS:
        applyRates = applyKissRates;
        break;
    case RATES_TYPE_ACTUAL:
        applyRates = applyActualRates;
        break;
    case RATES_TYPE_QUICK:
        applyRates = applyQuickRates;
        break;
    }
}

FAST_CODE void processRcCommand(void)
{
    if (rateCurveChanged()) {
        selectApplyRates();
        updateMaxRcRate();
    }
    bool updateSmoothing = false;
    if (isRxDataNew) {
        updateSmoothing = shouldUpdateSmoothing() || areSmoothingCutoffsPending;
        areSmoothingCutoffsPending = false;

        if (updateSmoothing) {
#ifdef USE_FEEDFORWARD
            // update FF smoothing
            updateFeedforwardFilters(&pidRuntime);
#endif
#ifdef USE_RC_SMOOTHING_FILTER
            if (rxConfig()->rc_smoothing) {
                rcSmoothingSetFilterCutoffs(&rcSmoothingData);
            }
#endif
        }
#ifdef USE_RC_SMOOTHING_FILTER
        DEBUG_SET(DEBUG_RC_SMOOTHING_RATE, 0, currentRxIntervalUs / 10);  //!< Frame Interval [unit:0.01ms]
        DEBUG_SET(DEBUG_RC_SMOOTHING_RATE, 3, updateSmoothing ? 1 : 0);   //!< Cutoffs Updated
#endif
        maxRcDeflectionAbs = 0.0f;
        // Autopilot yaw control including GPS Rescue. A yaw stick deflection past
        // the deadband hands yaw back to the pilot.
        yawFromAutopilot = autopilotYawControlActive()
            && fabsf(rcCommand[FD_YAW]) < rcUsSpanToNorm(autopilotConfig()->stickDeadband);

        for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {

            float angleRate;

            if (axis == FD_YAW && yawFromAutopilot) {
                angleRate = autopilotGetYawRate();
                rcDeflection[axis] = 0;
                rcDeflectionAbs[axis] = 0;
            } else {
                const float rcCommandf = rcCommand[axis];
                rcDeflection[axis] = rcCommandf;
                const float rcCommandfAbs = fabsf(rcCommandf);
                rcDeflectionAbs[axis] = rcCommandfAbs;
                maxRcDeflectionAbs = fmaxf(maxRcDeflectionAbs, rcCommandfAbs);

                angleRate = applyRates(axis, rcCommandf, rcCommandfAbs);
            }

#if ENABLE_PSAS
            unlimitedSetpoint[axis] = computeUnlimitedSetpoint(axis, angleRate);
#endif

            rawSetpoint[axis] = constrainf(angleRate, -1.0f * currentControlRateProfile->rate_limit[axis], 1.0f * currentControlRateProfile->rate_limit[axis]);
            DEBUG_SET(DEBUG_ANGLERATE, axis, angleRate);  //!< [index:0..2] Setpoint Rate ({roll|pitch|yaw}) [unit:dps]

#ifdef USE_FEEDFORWARD
            calculateFeedforward(&pidRuntime, axis);
#endif // USE_FEEDFORWARD

            // log the smoothed Rx Rate from non-outliers, this will not show the steps every three valid packets
            DEBUG_SET(DEBUG_RX_TIMING, 5, lrintf(smoothedRxRateHz));          //!< Smoothed RX Rate [unit:Hz]
            DEBUG_SET(DEBUG_RC_SMOOTHING, 5, lrintf(smoothedRxRateHz));       //!< Smoothed RX Rate [unit:Hz]
            DEBUG_SET(DEBUG_RC_SMOOTHING_RATE, 2, lrintf(smoothedRxRateHz));  //!< Smoothed RX Rate [unit:Hz]
        }
        // adjust unfiltered setpoint steps to camera angle (mixing Roll and Yaw)
        if (rxConfig()->fpvCamAngleDegrees && IS_RC_MODE_ACTIVE(BOXFPVANGLEMIX) && !FLIGHT_MODE(HEADFREE_MODE)) {
            scaleRawSetpointToFpvCamAngle();
        }
    }

#ifdef USE_RC_SMOOTHING_FILTER
    processRcSmoothingFilter();
#endif

    isRxDataNew = false;
}

FAST_CODE_NOINLINE void updateRcCommands(void)
{
    isRxDataNew = true;

    const float midrc = rcUsToNorm(rxConfig()->midrc);
    for (int axis = 0; axis < 3; axis++) {
        float rc = constrainf(rcGetChannel(axis) - midrc, NORMALISED_RANGE_MIN, NORMALISED_RANGE_MAX);
        float rcDeadband = 0;
        if (axis == ROLL || axis == PITCH) {
            rcDeadband = rcUsSpanToNorm(rcControlsConfig()->deadband);
        } else {
            rcDeadband = rcUsSpanToNorm(rcControlsConfig()->yaw_deadband);
            rc *= -GET_DIRECTION(rcControlsConfig()->yaw_control_reversed);
        }
        rcCommand[axis] = fapplyDeadband(rc, rcDeadband) / (NORMALISED_RANGE_MAX - rcDeadband);
    }

    float throttle;
    if (featureIsEnabled(FEATURE_3D)) {
        throttle = (constrainf(rcGetChannel(THROTTLE), NORMALISED_RANGE_MIN, NORMALISED_RANGE_MAX) - NORMALISED_RANGE_MIN) / NORMALISED_RANGE;
    } else {
        const float mincheck = rcUsToNorm(rxConfig()->mincheck);
        throttle = (constrainf(rcGetChannel(THROTTLE), mincheck, NORMALISED_RANGE_MAX) - mincheck) / (NORMALISED_RANGE_MAX - mincheck);
    }

    if (getLowVoltageCutoff()->enabled) {
        throttle *= getLowVoltageCutoff()->percentage / 100.0f;
    }

    rcCommand[THROTTLE] = rcLookupThrottle(throttle);

    if (featureIsEnabled(FEATURE_3D) && !failsafeIsActive()) {
        const float midThrottle = rcUsToThrottle(rxConfig()->midrc);
        if (!flight3DConfig()->switched_mode3d) {
            if (IS_RC_MODE_ACTIVE(BOX3D)) {
                rcCommand[THROTTLE] = midThrottle + rcCommand[THROTTLE] * (1.0f - midThrottle);
            }
        } else {
            if (IS_RC_MODE_ACTIVE(BOX3D)) {
                reverseMotors = true;
                rcCommand[THROTTLE] = midThrottle - rcCommand[THROTTLE] * midThrottle;
            } else {
                reverseMotors = false;
                rcCommand[THROTTLE] = midThrottle + rcCommand[THROTTLE] * (1.0f - midThrottle);
            }
        }
    }
    if (FLIGHT_MODE(HEADFREE_MODE)) {
        static vector3_t rcCommandBuff;

        rcCommandBuff.x = rcCommand[ROLL];
        rcCommandBuff.y = rcCommand[PITCH];
        if (!FLIGHT_MODE(ANGLE_MODE | ALT_HOLD_MODE | POS_HOLD_MODE | HORIZON_MODE | GPS_RESCUE_MODE)) {
            rcCommandBuff.z = rcCommand[YAW];
        } else {
            rcCommandBuff.z = 0;
        }
        imuQuaternionHeadfreeTransformVectorEarthToBody(&rcCommandBuff);
        rcCommand[ROLL] = rcCommandBuff.x;
        rcCommand[PITCH] = rcCommandBuff.y;
        if (!FLIGHT_MODE(ANGLE_MODE | ALT_HOLD_MODE | POS_HOLD_MODE | HORIZON_MODE | GPS_RESCUE_MODE)) {
            rcCommand[YAW] = rcCommandBuff.z;
        }
    }
}

void resetYawAxis(void)
{
    rcCommand[YAW] = 0;
    setpointRate[YAW] = 0;
}

bool isMotorsReversed(void)
{
    return reverseMotors;
}

// Calculates the y-coordinate of a point on a quadratic Bezier curve for a given x-coordinate.
// It first solves for the parameter t such that Bezier_x(t) = x, using the x control points (p0x, p1x, p2x).
// Then, it calculates the y-coordinate using the found t and the y control points (p0y, p1y, p2y).
static float quadraticBezier(float x, float p0x, float p1x, float p2x, float p0y, float p1y, float p2y)
{
    // Solve for t such that Bezier_x(t) = x
    // Bezier_x(t) = (1-t)^2*p0x + 2*(1-t)*t*p1x + t^2*p2x
    // Rearranging into A*t^2 + B*t + C = 0, where C = p0x - x
    float a = p0x - 2.0f * p1x + p2x;
    float b = 2.0f * p1x - 2.0f * p0x;
    float c = p0x - x;
    float t = 0.0f; // Default t

    // Solve the quadratic equation for t
    if (fabsf(a) < 1e-6f) { // Linear equation case (a is close to zero)
        if (fabsf(b) > 1e-6f) {
            t = -c / b;
        }
        // If both a and b are zero, t = 0 (degenerate case)
    } else {
        float disc = b * b - 4.0f * a * c;
        if (disc >= 0.0f) { // Real roots exist
            float sqrtD = sqrtf(disc);
            float t1 = (-b + sqrtD) / (2.0f * a);
            float t2 = (-b - sqrtD) / (2.0f * a);

            // Select the root within [0, 1], preferring t1 if both are valid.
            // Replicates the original solveQuadratic logic: use t1 if valid, otherwise use t2.
            if (t1 >= 0.0f && t1 <= 1.0f) {
                t = t1;
            } else {
                t = t2; // Use t2 even if it's outside [0, 1] as per original logic
            }
        }
        // If disc < 0, no real roots, t = 0.
    }

    // Clamp t to the valid range [0, 1] before calculating y
    t = constrainf(t, 0.0f, 1.0f);

    // Calculate y using the parameter t and y-control points
    return (1.0f - t) * (1.0f - t) * p0y + 2.0f * (1.0f - t) * t * p1y + t * t * p2y;
}

void updateMaxRcRate(void)
{
    for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
        maxRcRate[i] = applyRates(i, 1.0f, 1.0f);
    }
#if ENABLE_PSAS
    refreshUnlimitedSetpoint();
#endif
    captureRateCurveSignature(&lastRateCurveSignature);
    rateCurveSignatureValid = true;
}

void initRcProcessing(void)
{
    float thrMid   = currentControlRateProfile->thrMid8   / 100.0f;  // normalized x coordinate for hover point
    float expo     = currentControlRateProfile->thrExpo8   / 100.0f;  // normalized expo (0.0 .. 1.0)
    float thrHover = currentControlRateProfile->thrHover8 / 100.0f;  // normalized y coordinate for hover point

    /*
    Algorithm Overview:
      - thrMid and thrHover define a key point (hover point) in the throttle curve.
        - thrMid is the normalized x-coordinate at which the curve reaches the hover point.
        - thrHover is the normalized y-coordinate at that point.
      - The curve is built in two segments using quadratic Bezier interpolation:
        Segment 1: from (0, 0) to (thrMid, thrHover)
          - ymin = 0, ymid = thrHover.
          - The control point cp1y blends between (thrHover/2) for expo=0 and thrHover for expo=1.
        Segment 2: from (thrMid, thrHover) to (1, 1)
          - ymid = thrHover, ymax = 1.
          - The control point cp2y blends between [thrHover + (1 - thrHover) / 2] for expo=0 and thrHover for expo=1.
    */

    // control points: move between 'on the diagonal' and 'at the same height as the hover point'
    float cp1x = thrMid * 0.5f;
    float cp1y = thrHover * 0.5f * (1.0f + expo);
    float cp2x = (1.0f + thrMid) * 0.5f;
    float cp2y = (1.0f + ((thrHover - 1.0f) * 0.5f * (1.0f + expo)));

    // build throttle lookup table by solving for t so that Bézier_x(t)=x
    for (int i = 0; i < THROTTLE_LOOKUP_LENGTH; i++) {
        float x = (float)i / (THROTTLE_LOOKUP_LENGTH - 1);
        float y;

        if (x <= thrMid) {
            // Segment 1: Control points (0,0), (cp1x, cp1y), (thrMid, thrHover)
            y = quadraticBezier(x, 0.0f, cp1x, thrMid, 0.0f, cp1y, thrHover);
        } else {
            // Segment 2: Control points (thrMid, thrHover), (cp2x, cp2y), (1, 1)
            y = quadraticBezier(x, thrMid, cp2x, 1.0f, thrHover, cp2y, 1.0f);
        }

        lookupThrottleRC[i] = y;
    }

    selectApplyRates();

#ifdef USE_RC_SMOOTHING_FILTER
    rcSmoothingData.debugAxis = rxConfig()->rc_smoothing_debug_axis;

    rcSmoothingData.autoSmoothnessFactorSetpoint = 1.5f / (1.0f + (rxConfig()->rc_smoothing_auto_factor_rpy / 10.0f));
    rcSmoothingData.autoSmoothnessFactorThrottle = 1.5f / (1.0f + (rxConfig()->rc_smoothing_auto_factor_throttle / 10.0f));

    rcSmoothingData.setpointCutoffSetting = rxConfig()->rc_smoothing_setpoint_cutoff;
    rcSmoothingData.throttleCutoffSetting = rxConfig()->rc_smoothing_throttle_cutoff;

    rcSmoothingData.setpointCutoffFrequency = rcSmoothingData.setpointCutoffSetting; //initialise to user's cutoff setting, but if 0, will be replaced with auto values from rcSmoothingSetFilterCutoffs()
    rcSmoothingData.throttleCutoffFrequency = rcSmoothingData.throttleCutoffSetting;
#endif

    areSmoothingCutoffsPending = true;

#ifdef USE_FEEDFORWARD
    updateFeedforwardFilters(&pidRuntime);
    feedforwardAveraging = pidRuntime.feedforwardAveraging;
    pt1FilterInit(&feedforwardYawHoldLpf, 0.0f);
#endif // USE_FEEDFORWARD

    for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
#ifdef USE_FEEDFORWARD
        feedforwardSmoothed[i] = 0.0f;
        feedforwardRaw[i] = 0.0f;
        if (feedforwardAveraging) {
            laggedMovingAverageInit(&feedforwardDeltaAvg[i].filter, feedforwardAveraging + 1, (float *)&feedforwardDeltaAvg[i].buf[0]);
        }
#endif // USE_FEEDFORWARD
    }

    updateMaxRcRate();

#ifdef USE_YAW_SPIN_RECOVERY
    const int maxYawRate = (int)maxRcRate[FD_YAW];
    initYawSpinRecovery(maxYawRate);
#endif
}

// send rc smoothing details to blackbox
#ifdef USE_RC_SMOOTHING_FILTER
rcSmoothingFilter_t *getRcSmoothingData(void)
{
    return &rcSmoothingData;
}
#endif // USE_RC_SMOOTHING_FILTER
