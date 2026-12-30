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

#include "platform.h"

#include <math.h>
#include <string.h>

#if ENABLE_PSAS

#include "common/maths.h"

#include "fc/rc.h"
#include "fc/runtime_config.h"
#include "fc/rc_modes.h"

#include "sensors/acceleration.h"
#include "sensors/gyro.h"
#include "sensors/pitot.h"

#include "io/gps.h"

#include "build/debug.h"

#include "flight/mixer.h"
#include "flight/servos.h"
#include "flight/pid.h"
#include "flight/psas.h"
#include "flight/psas_trimming.h"

#include "config/config.h"
#include "config/config_psas.h"

FAST_DATA_ZERO_INIT psas_data_t psasData;
FAST_DATA_ZERO_INIT psasRuntime_t psasRuntime;

static bool isActivePSAS = false;
static bool isLiftCoefValid = false;
static float validLiftCoefTime = 0.0f;

static bool isEnabledAccelZController = false;
static bool isEnabledLiftCoefEstimation = false;
static bool isEnabledAoALimiter = false;

static pt1Filter_t psasPitchDampingLowpass;
static pt1Filter_t psasYawDampingLowpass;
static pt1Filter_t psasLiftCoefLowpass;
static pt1Filter_t psasAccelZLowpass;
static pt1Filter_t psasAccelYLowpass;

static bool hasEnteredPsasOnce = false;
static int lastPsasProfileIndex = -1;

// Entry-gate eligibility per axis, updated from pid.c via
// psasNotifyPidPassStick(). 100.0f means "not centered": the stick was above
// the deadband within PSAS_STICK_TIMEOUT_US, or no PID pass has recorded
// stick state since psasInit(). 0.0f means "centered": a PID pass recorded a
// centered stick.
static float pidPassDeflection[XYZ_AXIS_COUNT];
static uint32_t lastStickDeflectedTimeUs[XYZ_AXIS_COUNT];
static bool stickDeflected[XYZ_AXIS_COUNT];
static float trimDeadband;

// Quantized speedRelation (x1000) and the curve settings the cached gains
// were computed with. Quantization lets the cache hit for float speed sources
// (pitot, TPA) whose value jitters below the 0.1% step. The curve settings
// are part of the key so CLI `set` changes (which do not call psasInit())
// invalidate the cache without touching the CLI. speedRelation is always
// positive, so INT32_MIN is a safe "not computed yet" sentinel.
typedef struct {
    int32_t speedRelationQ;
    uint8_t mainCurvePower;
    uint8_t rollStickCurvePower;
    uint16_t mainCurveMin;
    uint16_t mainCurveMax;
    uint16_t stickCurveMin;
    uint16_t stickCurveMax;
    uint8_t enabledMask;
} psasSpeedCacheKey_t;

static psasSpeedCacheKey_t lastSpeedCacheKey = { .speedRelationQ = INT32_MIN };

PG_REGISTER_ARRAY_WITH_RESET_FN(psasProfile_t, PSAS_PROFILE_COUNT, psasProfiles, PG_PSAS_PROFILE, 1);
void resetPsasProfile(psasProfile_t *psasProfile)
{
    RESET_CONFIG(psasProfile_t, psasProfile,
    // Percent control output by pilot stick deflection
        .psas_stick_gain = {
            [FD_ROLL] = 100,
            [FD_PITCH] = 100,
            [FD_YAW] = 100,
        },
        // Percent control range addition by 1 degree per second angle rate * 1000
        .psas_damping_gain = {
            [FD_ROLL] = 20,
            [FD_PITCH] = 50,
            [FD_YAW] = 50,
        },
        .psas_pitch_damping_filter_freq = 30,  // pitch damping filter cut freq 0.3Hz (Tf=0.531s)
        .psas_accel_z_filter_freq = 30,        // accel Z filter cut freq Hz * 10, 3Hz
        .psas_pitch_stability_gain = 0,        // percent control range addition by 1g accel z change *10
        .psas_yaw_damping_filter_freq = 5,     // yaw damping filter cut freq 0.05Hz (Tf=3s)
        .psas_accel_y_filter_freq = 10,        // accel Y filter cut freq Hz * 10, 1Hz
        .psas_yaw_stability_gain = 25,         // percent control by 1g Y accel change *10
        .psas_pitch_accel_p_gain = 0,          // elevator for 1g Z accel difference in % *10
        .psas_pitch_accel_i_gain = 0,          // elevator speed for 1g Z accel difference in %/sec
        .psas_pitch_accel_max = 40,            // maximal positive Z accel value *10
        .psas_pitch_accel_min = 40,            // maximal negative Z accel value *10
        .psas_wing_load = 0,                   // wing load (mass / WingArea) g/decimeter^2 * 10. The g/decimeter^2 units is more comfortable for perception, than kg/m^2.
        .psas_air_density = 1225,              // The current atmosphere air density [g/m^3], the MSA 1225 g/m^3 value is default. TODO: Dynamical air density computing by using baro sensors data
        .psas_lift_c_limit = 10,               // Limit aerodynamics lift force coefficient value *10
        .psas_aoa_limiter_gain = 0,            // elevator speed for 0.1 lift force coef difference in %/sec
        .psas_lift_coef_filter_freq = 50,      // aoa limiter lift coef filter cut freq 5Hz * 10
        .psas_aoa_limiter_forecast_time = 10,  // aoa limiter lift coef forecast time, 0.1s  *100
        .psas_aoa_limiter_tau_return = 10,     // aoa limiter tau value, to return zero I value output 1s * 10
        .psas_servo_time = 90,                 // minimal time of servo movement from neutrale to maximum, ms
        .psas_roll_yaw_clift_start = 8,        // Aerodynamics lift force coef to start yaw control for roll rotation  *10
        .psas_roll_yaw_clift_stop = 10,        // Aerodynamics lift force coef to maximum yaw control for roll rotation  *10
        .psas_roll_to_yaw_link = 0,            // The maximal yaw control value to support roll rotation, % *10

        // Enable speed curve for the PSAS gains
        .psas_speed_curve_enabled_mask = 0,
        .psas_speed_optimum_vref = 20,         // Reference speed value which has optimal plane settins m/s
        .psas_speed_main_curve_power = 20,     // Speed gain curves power for damping, stability, pitch and yaw sticks *0.1
        .psas_speed_roll_stick_curve_power = 10, // Speed gain curves power for roll stick *0.1
        .psas_speed_main_curve_min = 20,       // Speed gain minimum for damping and stability *0.01
        .psas_speed_main_curve_max = 200,      // Speed gain maximum for damping and stability *0.01
        .psas_speed_stick_curve_min = 50,      // Speed gain minimum for sticks *0.01
        .psas_speed_stick_curve_max = 200,     // Speed gain maximum for sticks *0.01
        .psas_speed_curve_mode = SPEED_CURVE_MODE_TPA, // Use just Acro mode TPA hyperbolic curves
        .psas_trim_enabled_mask = 0,    // Trimming disabled by default
        .psas_trim_deadband = 25,       // Trim activations stick limit, *0.1 %
        .psas_trim_lowpass_time = 1000, // Stick LowPass filters time, ms
        .psas_trim_rate = 40,           // Trim I term, *0.01 1/s
        .psas_trim_limit = 50,          // Trim output limit, %
        .psas_trim_tau_reset = 350,     // Trim reset time, ms
        // Neutral trimming position, %
        .psas_trim_neutral = {
            [FD_ROLL] = 0,
            [FD_PITCH] = 0,
            [FD_YAW] = 0,
        },
        .psas_trim_entry_mode = PSAS_TRIM_ENTRY_OFF,     // Controlling when the PID-derived entry offset is applied (psasTrimEntryMode_e values)
    );
}

void pgResetFn_psasProfiles(psasProfile_t *psasProfiles)
{
    for (int i = 0; i < PSAS_PROFILE_COUNT; i++) {
        resetPsasProfile(&psasProfiles[i]);
    }
}

static void psasFiltersInit(const psasProfile_t *psasProfile)
{
    pt1FilterInit(&psasPitchDampingLowpass, pt1FilterGain(psasProfile->psas_pitch_damping_filter_freq * 0.01f, pidRuntime.dT));
    pt1FilterInit(&psasYawDampingLowpass, pt1FilterGain(psasProfile->psas_yaw_damping_filter_freq * 0.01f, pidRuntime.dT));
    pt1FilterInit(&psasLiftCoefLowpass, pt1FilterGain(psasProfile->psas_lift_coef_filter_freq * 0.1f, pidRuntime.dT));
    pt1FilterInit(&psasAccelZLowpass, pt1FilterGain(psasProfile->psas_accel_z_filter_freq * 0.1f, pidRuntime.dT));
    psasAccelZLowpass.state = 1.0f;
    pt1FilterInit(&psasAccelYLowpass, pt1FilterGain(psasProfile->psas_accel_y_filter_freq * 0.1f, pidRuntime.dT));
}

// Reset the all PSAS filters state to prevent initial issues during multiple PSAS switch On/Off
static void psasFiltersReset(void)
{
    psasPitchDampingLowpass.state = 0.0f;
    psasYawDampingLowpass.state = 0.0f;
    psasLiftCoefLowpass.state = 0.0f;
    psasAccelZLowpass.state = 1.0f;
    psasAccelYLowpass.state = 0.0f;
}

void psasInit(const psasProfile_t *psasProfile)
{
    psasFiltersInit(psasProfile);
    lastSpeedCacheKey.speedRelationQ = INT32_MIN;  // force recompute of speed-curve gains
    for (uint8_t axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        psasRuntime.stick_gain[axis] = psasProfile->psas_stick_gain[axis];
        psasRuntime.damping_gain[axis] = psasProfile->psas_damping_gain[axis] * 0.001f;
        psasRuntime.speed_gains.stick[axis] = 1.0f;
        psasRuntime.speed_gains.main[axis] = 1.0f;
    }
    psasRuntime.pitch_stability_gain = psasProfile->psas_pitch_stability_gain * 0.1f;
    psasRuntime.pitch_accel_p_gain = psasProfile->psas_pitch_accel_p_gain * 0.1f;
    psasRuntime.pitch_accel_i_gain = psasProfile->psas_pitch_accel_i_gain;
    psasRuntime.pitch_accel_min = -psasProfile->psas_pitch_accel_min * 0.1f;
    psasRuntime.pitch_accel_max = psasProfile->psas_pitch_accel_max * 0.1f;
    psasRuntime.yaw_stability_gain = psasProfile->psas_yaw_stability_gain * 0.1f;
    psasRuntime.wing_load = psasProfile->psas_wing_load * 0.01f;
    psasRuntime.air_density = psasProfile->psas_air_density * 0.001f;
    psasRuntime.lift_c_limit = psasProfile->psas_lift_c_limit * 0.1f;
    psasRuntime.aoa_limiter_gain = psasProfile->psas_aoa_limiter_gain * 10.0f;
    psasRuntime.aoa_limiter_forecast_time = psasProfile->psas_aoa_limiter_forecast_time * 0.01f;
    psasRuntime.aoa_limiter_tau_return = psasProfile->psas_aoa_limiter_tau_return * 0.1f;
    psasRuntime.servoVelocityLimit = 100.0f / (psasProfile->psas_servo_time * 0.001f); // Limit servo velocity %/s. The psas_servo_time can not be zero - the CLI minimum value is 5.
    psasRuntime.roll_yaw_clift_start = psasProfile->psas_roll_yaw_clift_start * 0.1f;
    psasRuntime.roll_yaw_clift_stop = psasProfile->psas_roll_yaw_clift_stop * 0.1f;
    psasRuntime.roll_to_yaw_link = psasProfile->psas_roll_to_yaw_link * 0.1f;

    isEnabledAccelZController = sensors(SENSOR_ACC) && psasProfile->psas_pitch_accel_i_gain != 0; // Enable controller for non zero I. The P (psas_pitch_accel_p_gain) is an additional option
#if defined(USE_PITOT) || defined(USE_GPS)
    isEnabledLiftCoefEstimation = sensors(SENSOR_ACC) && psasProfile->psas_wing_load != 0;
    isEnabledAoALimiter = isEnabledLiftCoefEstimation && psasProfile->psas_aoa_limiter_gain != 0;
#endif

    psasData.pitch.I = 0.0f;
    isLiftCoefValid = false;
    validLiftCoefTime = 0.0f;

    const uint8_t prevTrimState = getPsasTrimmingState();
    psasTrimmingInit(psasProfile);

    // Same-profile config refresh with a held trim (FIX/ADJUSTMENT) is not a new trim session:
    // preserve completed FIRST-entry history so the held trim is not replaced by a PID-derived offset on the next PSAS entry.
    // A different profile or a neutral/OFF trim allows entry capture again.
    const uint8_t profileIndex = getCurrentPsasProfileIndex();
    const bool heldTrim = prevTrimState != TRIMMING_OFF;
    if ((int)profileIndex != lastPsasProfileIndex || !heldTrim) {
        hasEnteredPsasOnce = false;
    }
    lastPsasProfileIndex = profileIndex;



    trimDeadband = psasProfile->psas_trim_deadband * 0.1f;
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        // No PID pass has recorded eligibility since this init; treat the axis
        // as "not centered" so a retained pidData.Sum cannot become an entry
        // offset until a new PID pass records the stick state.
        pidPassDeflection[axis] = 100.0f;
        lastStickDeflectedTimeUs[axis] = 0;
        stickDeflected[axis] = false;
    }
}

void psasCopyProfile(uint8_t dstPsasProfileIndex, uint8_t srcPsasProfileIndex)
{
    if (dstPsasProfileIndex < PSAS_PROFILE_COUNT && srcPsasProfileIndex < PSAS_PROFILE_COUNT
        && dstPsasProfileIndex != srcPsasProfileIndex) {
        memcpy(psasProfilesMutable(dstPsasProfileIndex), psasProfilesMutable(srcPsasProfileIndex), sizeof(psasProfile_t));
        if (getCurrentPsasProfileIndex() == dstPsasProfileIndex) {
            psasInit(currentPsasProfile);
        }
    }
}

static inline int16_t saturateToInt16(float value)
{
    if (value > 32767.0f) {
        return 32767;
    }
    if (value < -32768.0f) {
        return -32768;
    }
    return lrintf(value);
}

void psasNotifyPidPassStick(int axis, float stickPercent, timeUs_t now)
{
    if (stickPercent >= trimDeadband) {
        lastStickDeflectedTimeUs[axis] = now;
        stickDeflected[axis] = true;
    }
    if (stickDeflected[axis] && (uint32_t)(now - lastStickDeflectedTimeUs[axis]) >= PSAS_STICK_TIMEOUT_US) {
        stickDeflected[axis] = false;
    }
    const bool stickRecentlyDeflected = stickDeflected[axis];
    pidPassDeflection[axis] = stickRecentlyDeflected ? 100.0f : 0.0f;
}

static void FAST_CODE_NOINLINE computeLiftCoefficient(float accelZ, float *liftCoef, float *liftCoefVelocity)
{
    static float liftCoefLast = 0.0f; // liftCoefLast is full defined after timeForValid time, its first value does not matter after any re-init
    const float timeForValid = 3.0f;
    const float pressureThreshold = 1.4f;    // air speed pressure threshold (Pa), the speed is about 1.5 m/s for pressure 1.4Pa
    float airSpeedPressure = 0.0f;
    *liftCoef = 0.0f;
    *liftCoefVelocity = 0.0f;

#ifdef USE_PITOT
     if (sensors(SENSOR_PITOT) && pitotIsCalibrated()) {
         airSpeedPressure = MAX(pitot.diffPressure, 0.0f);
     }
#ifdef USE_GPS
    else if (!pitotIsConfigured()) // Use GPS only, when Pitot is not included or disabled by user
#endif
#endif
#ifdef USE_GPS
     if (STATE(GPS_FIX) && gpsSol.numSat > GPS_MIN_SAT_COUNT) {
         airSpeedPressure = psasRuntime.air_density * sq(0.01f * gpsSol.speed3d) / 2.0f;
     }
#endif

    if (airSpeedPressure > pressureThreshold) {
        *liftCoef = accelZ * psasRuntime.wing_load * G_ACCELERATION / airSpeedPressure;
        *liftCoef = pt1FilterApply(&psasLiftCoefLowpass, *liftCoef);
        *liftCoefVelocity = (*liftCoef - liftCoefLast) / pidRuntime.dT;
        liftCoefLast = *liftCoef;
        // Enable AoA limiter after ~3s of stable lift to avoid triggering during launch
        if (!isLiftCoefValid) {
            if (*liftCoef < psasRuntime.lift_c_limit && *liftCoef > -psasRuntime.lift_c_limit) {
                validLiftCoefTime += pidRuntime.dT;
                if (validLiftCoefTime > timeForValid) {
                    isLiftCoefValid = true;
                }
            } else {
                validLiftCoefTime = 0.0f;
            }
            if (!isLiftCoefValid) {
                *liftCoef = 0.0f;
                *liftCoefVelocity = 0.0f;
            }
        }
    } else {
        isLiftCoefValid = false;
        validLiftCoefTime = 0.0f;
        liftCoefLast = 0.0f;
    }
}

// Accel Z (G load) error integrator with weak P-term: stick → desired G, I-term eliminates offset (astatic).
STATIC_UNIT_TESTED float FAST_CODE_NOINLINE updateAccelZHoldingController(float pitchStick, float accelZ)
{
    float pitch_accel_max = psasRuntime.pitch_accel_max;
    float pitch_accel_min = psasRuntime.pitch_accel_min;
    // Decrease min and max accel z value at lower airspeed when pitch stick speed gain is enabled
    if (psasRuntime.speed_gains.stick[FD_PITCH] > 1.0f) {
        pitch_accel_max = MAX(pitch_accel_max / psasRuntime.speed_gains.stick[FD_PITCH], 2.0f);
        pitch_accel_min = MIN(pitch_accel_min / psasRuntime.speed_gains.stick[FD_PITCH], -1.0f);
    }

    float accelReq = pitchStick < 0.0f ? (1.0f - pitch_accel_max) * pitchStick + 1.0f
                                      : -(1.0f - pitch_accel_min) * pitchStick + 1.0f;
    float accelDelta = accelZ - accelReq;
    float servoVelocity = accelDelta * psasRuntime.pitch_accel_i_gain;
    servoVelocity = constrainf(servoVelocity, -psasRuntime.servoVelocityLimit, psasRuntime.servoVelocityLimit);

    psasData.pitch.I += servoVelocity * pidRuntime.dT;
    float deltaAccP = accelDelta * psasRuntime.pitch_accel_p_gain;

    DEBUG_SET(DEBUG_PSAS, 3, saturateToInt16(accelReq * 10.0f)); //!< Accel Z required [unit:0.1g]
    DEBUG_SET(DEBUG_PSAS, 4, saturateToInt16(accelDelta * 10.0f)); //!< Accel Z delta [unit:0.1g]
    DEBUG_SET(DEBUG_PSAS, 5, saturateToInt16(deltaAccP * 10.0f)); //!< Accel Z P [unit:0.1%]

    return deltaAccP;
}

// The angle of attack limiter. The aerodynamics lift force coefficient depends by angle of attack. Therefore it possible to use this coef instead of AoA value.
static bool FAST_CODE_NOINLINE updateAngleOfAttackLimiter(float liftCoef, float liftCoefVelocity)
{
    bool isLimitAoA = false;

    float liftCoefDiff = 0.0f;
    float servoVelocity = 0.0f;

    if (IS_RC_MODE_ACTIVE(BOXAOALIMITER)) {
        if (isLiftCoefValid) {
            psasData.pitch.aoaLimiterState = LIMITER_ON;
            const float liftCoefForecastChange = liftCoefVelocity * psasRuntime.aoa_limiter_forecast_time;
            if (liftCoef > 0.0f) {
                if (liftCoefForecastChange > 0.0f) {
                    liftCoef += liftCoefForecastChange;
                }
                liftCoefDiff = liftCoef - psasRuntime.lift_c_limit;
                if (liftCoefDiff > 0.0f) {
                    isLimitAoA = true;
                    servoVelocity = liftCoefDiff * psasRuntime.aoa_limiter_gain;
                    servoVelocity = constrainf(servoVelocity, -psasRuntime.servoVelocityLimit, psasRuntime.servoVelocityLimit);
                }
            } else {
                if (liftCoefForecastChange < 0.0f) {
                    liftCoef += liftCoefForecastChange;
                }
                liftCoefDiff = liftCoef + psasRuntime.lift_c_limit;
                if (liftCoefDiff < 0.0f) {
                    isLimitAoA = true;
                    servoVelocity = liftCoefDiff * psasRuntime.aoa_limiter_gain;
                    servoVelocity = constrainf(servoVelocity, -psasRuntime.servoVelocityLimit, psasRuntime.servoVelocityLimit);
                }
            }
        } else {
            psasData.pitch.aoaLimiterState = LIMITER_NOT_READY;
        }
    }

    if (isLimitAoA) {
        psasData.pitch.I += servoVelocity * pidRuntime.dT;
        psasData.pitch.aoaLimiterState = LIMITER_ACTIVE;
    } else if (!isEnabledAccelZController) {
        // Decay the AoA limiter I value when the limiter is off or lift coeff is not valid
        psasData.pitch.I -= psasData.pitch.I / psasRuntime.aoa_limiter_tau_return * pidRuntime.dT; // The psas_aoa_limiter_tau_return can not be zero - the CLI minimum value is 1.
    }

    DEBUG_SET(DEBUG_PSAS, 6, saturateToInt16(liftCoefDiff * 100.0f)); //!< Lift coeff delta [unit:0.01]
    DEBUG_SET(DEBUG_PSAS, 7, isLimitAoA ? 1 : 0); //!< AoA limiter is on

    return isLimitAoA;
}

// Roll to yaw control cross link to improve roll rotation at high angle of attack
static float FAST_CODE_NOINLINE rollToYawCrossLinkControl(const psasProfile_t *psasProfile, float rollPilotControl, float liftCoef)
{
    if (!isLiftCoefValid || psasProfile->psas_roll_to_yaw_link == 0) {
        return 0.0f;
    }

    float crossYawControl = 0.0f;
    const float denom = (psasRuntime.roll_yaw_clift_stop - psasRuntime.roll_yaw_clift_start);
    if (liftCoef > psasRuntime.roll_yaw_clift_start && denom > 1e-6f) {
        float k = (liftCoef - psasRuntime.roll_yaw_clift_start) / denom;
        k = constrainf(k, 0.0f, 1.0f);
        const float rollInput = constrainf(0.01f * rollPilotControl, -1.0f, 1.0f);
        crossYawControl = k * rollInput * psasRuntime.roll_to_yaw_link;
    }

    return crossYawControl;
}

// Compute speed relation power. The power value is *0.1
static float FAST_CODE_NOINLINE computePower(float speedRelation, uint8_t power)
{
    switch (power) {
    case 20:
        return speedRelation * speedRelation;
    case 10:
        return speedRelation;
    case 5:
        return sqrtf(speedRelation);
    case 30:
        return speedRelation * speedRelation * speedRelation;
    default:
        return exp2f(0.1f * power * log2f(speedRelation));
    }
}

static void FAST_CODE_NOINLINE psasComputeAirspeedGains(const psasProfile_t *psasProfile)
{
    // Reset every disabled gain to unity before any early return.
    // CLI `set` can clear enable bits without calling psasInit(), and the TPA
    // branch never updates the cache key, so neither the mask==0 branch nor
    // cache validity can be relied on to restore neutral gains.
    for (uint8_t axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        if ((psasProfile->psas_speed_curve_enabled_mask & (1 << axis)) == 0) {
            psasRuntime.speed_gains.main[axis] = 1.0f;
        }
        if ((psasProfile->psas_speed_curve_enabled_mask & (1 << (axis + XYZ_AXIS_COUNT))) == 0) {
            psasRuntime.speed_gains.stick[axis] = 1.0f;
        }
    }

    if (psasProfile->psas_speed_curve_enabled_mask == 0) {
        // Curve disabled: gains already reset to unity above.
        // Reset the cache key so re-enabling the curve recomputes
        // instead of hitting a stale entry.
        lastSpeedCacheKey.speedRelationQ = INT32_MIN;
        DEBUG_SET(DEBUG_PSAS, 0, 100); //!< Main speed curve [unit:%]
        DEBUG_SET(DEBUG_PSAS, 1, 100); //!< Stick speed curve [unit:%]
        return;
    }

    float speed;
    switch (psasProfile->psas_speed_curve_mode) {
    // Use Acro mode TPA hyperbolic curves for PSAS
    case SPEED_CURVE_MODE_TPA:
        for (uint8_t axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
            float tpaCurve = getTpaFactor(currentPidProfile, axis, TERM_D);
            if ((psasProfile->psas_speed_curve_enabled_mask & (1 << axis)) != 0) {
                psasRuntime.speed_gains.main[axis] = tpaCurve;
            }
            if ((psasProfile->psas_speed_curve_enabled_mask & (1 << (axis + XYZ_AXIS_COUNT))) != 0) {
                psasRuntime.speed_gains.stick[axis] = tpaCurve;
            }
        }
        // TPA writes gains directly without a key. Invalidate so that
        // switching back to a speed source recomputes instead of hitting
        // the key that was left over from before TPA.
        lastSpeedCacheKey.speedRelationQ = INT32_MIN;
        // Log the factor shared by roll and pitch; yaw can have its own on wings
        DEBUG_SET(DEBUG_PSAS, 0, saturateToInt16(getTpaFactor(currentPidProfile, FD_PITCH, TERM_D) * 100.0f)); //!< Main speed curve [unit:%]
        DEBUG_SET(DEBUG_PSAS, 1, saturateToInt16(getTpaFactor(currentPidProfile, FD_PITCH, TERM_D) * 100.0f)); //!< Stick speed curve [unit:%]
        return;

    // Use GPS speed for PSAS curves
    case SPEED_CURVE_MODE_SPEED_GPS:
#ifdef USE_GPS
        if (STATE(GPS_FIX) && gpsSol.numSat > GPS_MIN_SAT_COUNT) {
            speed = 0.01f * gpsSol.speed3d;
        } else {
            speed = psasProfile->psas_speed_optimum_vref;
        }
#else
        speed = psasProfile->psas_speed_optimum_vref;
#endif
        break;

    // Use TPA airspeed estimation for PSAS curves
    case SPEED_CURVE_MODE_AIRSPEED_TPA:
#ifdef USE_WING
        speed = pidRuntime.tpaSpeed.speed;
#else
        speed = psasProfile->psas_speed_optimum_vref;
#endif
        break;

    // Use PITOT sensor airspeed  for PSAS curves
    case SPEED_CURVE_MODE_AIRSPEED_PITOT:
#ifdef USE_PITOT
        if (sensors(SENSOR_PITOT) && pitotIsCalibrated()) {
            speed = MAX(pitot.airspeed, 0.0f) * 0.01f;
        } else {
            speed = psasProfile->psas_speed_optimum_vref;
        }
#else
        speed = psasProfile->psas_speed_optimum_vref;
#endif
        break;

    default:
        speed = psasProfile->psas_speed_optimum_vref;
    }

    // Compute PSAS hyperbolic curves
    float speedRelation = psasProfile->psas_speed_optimum_vref / MAX(speed, 0.1f);

    // The speed input (GPS, pitot, TPA estimate) updates orders of magnitude
    // slower than the PID loop. Quantize speedRelation to 0.1% and skip the
    // computePower() recompute when the quantized value has not changed; the
    // cached gains stay valid. The 0.1% step bounds the gain step to
    // (1.001^(power/10) - 1), i.e. ~0.2% at the default power of 20.
    const int32_t speedRelationQ = lrintf(speedRelation * 1000.0f);
    psasSpeedCacheKey_t key = {0};
    key.speedRelationQ = speedRelationQ;
    key.mainCurvePower = psasProfile->psas_speed_main_curve_power;
    key.rollStickCurvePower = psasProfile->psas_speed_roll_stick_curve_power;
    key.mainCurveMin = psasProfile->psas_speed_main_curve_min;
    key.mainCurveMax = psasProfile->psas_speed_main_curve_max;
    key.stickCurveMin = psasProfile->psas_speed_stick_curve_min;
    key.stickCurveMax = psasProfile->psas_speed_stick_curve_max;
    key.enabledMask = psasProfile->psas_speed_curve_enabled_mask;
    if (memcmp(&key, &lastSpeedCacheKey, sizeof(key)) == 0) {
        return;
    }
    lastSpeedCacheKey = key;

    float curve = computePower(speedRelation, psasProfile->psas_speed_main_curve_power);
    float mainCurve = constrainf(curve, psasProfile->psas_speed_main_curve_min * 0.01f, psasProfile->psas_speed_main_curve_max * 0.01f);
    for (uint8_t axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        if ((psasProfile->psas_speed_curve_enabled_mask & (1 << axis)) != 0) {
            psasRuntime.speed_gains.main[axis] = mainCurve;
        }
    }
    DEBUG_SET(DEBUG_PSAS, 0, saturateToInt16(mainCurve * 100.0f)); //!< Main speed curve [unit:%]

    float stickCurve = constrainf(curve, psasProfile->psas_speed_stick_curve_min * 0.01f, psasProfile->psas_speed_stick_curve_max * 0.01f);
    if ((psasProfile->psas_speed_curve_enabled_mask & (1 << (FD_PITCH + XYZ_AXIS_COUNT))) != 0) {
        psasRuntime.speed_gains.stick[FD_PITCH] = stickCurve;
    }
    if ((psasProfile->psas_speed_curve_enabled_mask & (1 << (FD_YAW + XYZ_AXIS_COUNT))) != 0) {
        psasRuntime.speed_gains.stick[FD_YAW] = stickCurve;
    }
    DEBUG_SET(DEBUG_PSAS, 1, saturateToInt16(stickCurve * 100.0f)); //!< Stick speed curve [unit:%]

    if ((psasProfile->psas_speed_curve_enabled_mask & (1 << (FD_ROLL + XYZ_AXIS_COUNT))) != 0) {
        float rollStickCurve = computePower(speedRelation, psasProfile->psas_speed_roll_stick_curve_power);
        rollStickCurve = constrainf(rollStickCurve, psasProfile->psas_speed_stick_curve_min * 0.01f, psasProfile->psas_speed_stick_curve_max * 0.01f);
        psasRuntime.speed_gains.stick[FD_ROLL] = rollStickCurve;
    }
}

bool isPsasOutputActive(void)
{
    return FLIGHT_MODE(PSAS_MODE) && !FLIGHT_MODE(FAILSAFE_MODE);
}

static void FAST_CODE_NOINLINE psasUpdate(const psasProfile_t *psasProfile)
{
    psasComputeAirspeedGains(psasProfile);

    // Pitch channel
    // Pilot pitch control
    // The positive stick and servos deflection gives positive pitch rotation (the nose moves down)
    const float pitchStick = getStickDeflectionWithCurves(FD_PITCH);
    psasData.pitch.pilot = pitchStick * psasRuntime.stick_gain[FD_PITCH];
    psasData.pitch.pilot *= psasRuntime.speed_gains.stick[FD_PITCH];
    psasData.pitch.trimming = getPsasTrimmingOutput(FD_PITCH);

    // Plane pitch damping improvement
    float gyroPitch = 0.0f;
    if (psasProfile->psas_pitch_damping_filter_freq != 0 && !gyroOverflowDetected()) {
        gyroPitch = gyro.gyroADCf[FD_PITCH];
        float gyroPitchLow = pt1FilterApply(&psasPitchDampingLowpass, gyroPitch);
        gyroPitch -= gyroPitchLow;      // Damping the pitch gyro high freq part only
    }
    // On the positive pitch gyro rotation (nose to down direction) it needs to turn nose up, therefore it needs to use negative sign
    psasData.pitch.damping = -1.0f * gyroPitch * psasRuntime.damping_gain[FD_PITCH];
    psasData.pitch.damping *= psasRuntime.speed_gains.main[FD_PITCH];

    // Plane pitch stability improvement
    float accelZ = 1.0f;
    float accelZFiltered = 1.0f;
    if (sensors(SENSOR_ACC)) {
        accelZ = acc.accADC.z * acc.dev.acc_1G_rec;
        if (psasProfile->psas_accel_z_filter_freq != 0) {
            accelZFiltered = pt1FilterApply(&psasAccelZLowpass, accelZ);
        } else {
            accelZFiltered = accelZ;
        }
    }
    // On the positive accel Z value (up direction) it needs to turn nose down, therefore it needs to use positive sign
    psasData.pitch.stability = (accelZFiltered - 1.0f) * psasRuntime.pitch_stability_gain;
    psasData.pitch.stability *= psasRuntime.speed_gains.main[FD_PITCH];

    psasData.pitch.Sum = psasData.pitch.pilot + psasData.pitch.damping +
                         psasData.pitch.stability + psasData.pitch.trimming;

    // Additional features
    // We have not got the angle of attack (AoA) sensor
    // Therefore to use lift coefficient instead of AoA. It is proportional AoA in the linear region
    float liftCoef = 0.0f;
    float liftCoefVelocity = 0.0f;
    if (isEnabledLiftCoefEstimation) {
        computeLiftCoefficient(accelZ, &liftCoef, &liftCoefVelocity);
    }

    // If the lift coefficent (angle of attack) is valid and its value is over limit, then limit value.
    bool isLimitAoA = false;
    psasData.pitch.aoaLimiterState = LIMITER_DISABLED;
    if (isEnabledAoALimiter) {
        isLimitAoA = updateAngleOfAttackLimiter(liftCoef, liftCoefVelocity);
    } else {
        DEBUG_SET(DEBUG_PSAS, 6, 0); //!< Lift coeff delta [unit:0.01]
        DEBUG_SET(DEBUG_PSAS, 7, 0); //!< AoA limiter is on
    }

    // Else, if the lift coefficent (angle of attack) value is normal then hold required G load (accel z) value.
    psasData.pitch.accelP = 0.0f;
    if (isEnabledAccelZController && !isLimitAoA) {
        psasData.pitch.accelP = updateAccelZHoldingController(pitchStick, accelZ);
        psasData.pitch.Sum += psasData.pitch.accelP;
    } else { // reset AccelZ holding controller debugs data when it is not enabled
        DEBUG_SET(DEBUG_PSAS, 3, 0); //!< Accel Z required [unit:0.1g]
        DEBUG_SET(DEBUG_PSAS, 4, 0); //!< Accel Z delta [unit:0.1g]
        DEBUG_SET(DEBUG_PSAS, 5, 0); //!< Accel Z P [unit:0.1%]
    }

    psasData.pitch.Sum = constrainf(psasData.pitch.Sum, -100.0f, 100.0f);

    // The AoA limiter and Accel Z controller accumulate pitch I value
    // limit integrator output and add it to Sum
    if (isEnabledAoALimiter || isEnabledAccelZController) {
        float output = psasData.pitch.Sum + psasData.pitch.I;
        if (output > 100.0f) {
            psasData.pitch.I = 100.0f - psasData.pitch.Sum;
        } else if (output < -100.0f) {
            psasData.pitch.I = -100.0f - psasData.pitch.Sum;
        }

        // Add integrator output to Sum value
        psasData.pitch.Sum += psasData.pitch.I;
    }

    // Roll channel
    // Pilot roll control
    // The positive stick and servos deflection gives positive roll rotation (on the right side)
    psasData.roll.pilot = getStickDeflectionWithCurves(FD_ROLL) * psasRuntime.stick_gain[FD_ROLL];
    psasData.roll.pilot *= psasRuntime.speed_gains.stick[FD_ROLL];
    psasData.roll.trimming =  getPsasTrimmingOutput(FD_ROLL);

    // Plane roll damping improvement
    // On the positive roll gyro rotation (on the right side direction) it needs to turn plane on the left, therefore it needs to use negative sign
    if (!gyroOverflowDetected()) {
        psasData.roll.damping = -1.0f * gyro.gyroADCf[FD_ROLL] * psasRuntime.damping_gain[FD_ROLL];
    } else {
        psasData.roll.damping = 0.0f;
    }
    psasData.roll.damping *= psasRuntime.speed_gains.main[FD_ROLL];

    psasData.roll.Sum = psasData.roll.pilot + psasData.roll.damping + psasData.roll.trimming;
    psasData.roll.Sum = constrainf(psasData.roll.Sum, -100.0f, 100.0f);

    // Yaw channel
    // Pilot yaw control
    // The positive rudder deflection gives positive yaw rotation (the nose moves to the left side)
    psasData.yaw.pilot = getStickDeflectionWithCurves(FD_YAW) * psasRuntime.stick_gain[FD_YAW];
    psasData.yaw.pilot *= psasRuntime.speed_gains.stick[FD_YAW];
    psasData.yaw.trimming = getPsasTrimmingOutput(FD_YAW);

    // Plane yaw damping improvement
    float gyroYaw = 0.0f;
    if (psasProfile->psas_yaw_damping_filter_freq != 0 && !gyroOverflowDetected()) {
        gyroYaw = gyro.gyroADCf[FD_YAW];
        float gyroYawLow = pt1FilterApply(&psasYawDampingLowpass, gyroYaw);
        gyroYaw -= gyroYawLow; // Damping the yaw gyro high freq part only
    }
    // On the positive yaw gyro rotation (left side direction) it needs to turn nose on the right, therefore it needs to use negative sign
    psasData.yaw.damping = -gyroYaw * psasRuntime.damping_gain[FD_YAW];
    psasData.yaw.damping *= psasRuntime.speed_gains.main[FD_YAW];

    // Plane yaw stability improvement
    float accelYFiltered = 0.0f;
    if (sensors(SENSOR_ACC)) {
        float accelY = acc.accADC.y * acc.dev.acc_1G_rec;
        if (psasProfile->psas_accel_y_filter_freq != 0) {
            accelYFiltered = pt1FilterApply(&psasAccelYLowpass, accelY);
        } else {
            accelYFiltered = accelY;
        }
    }
    // On the positive accel Y value (left side direction) it needs to turn nose on the right, therefore it needs to use negative sign
    psasData.yaw.stability = -accelYFiltered * psasRuntime.yaw_stability_gain;
    psasData.yaw.stability *= psasRuntime.speed_gains.main[FD_YAW];

    // The roll rotation to yaw channel cross link to improve roll rotation on the high angle of attack flight
    // On the right roll rotation it needs the nose on the right yaw rotation, therefore it needs to use negative sign
    psasData.yaw.rollToYawCrossLink = -rollToYawCrossLinkControl(psasProfile, psasData.roll.pilot, liftCoef);

    psasData.yaw.Sum = psasData.yaw.pilot + psasData.yaw.damping +
                       psasData.yaw.stability + psasData.yaw.rollToYawCrossLink + psasData.yaw.trimming;
    psasData.yaw.Sum = constrainf(psasData.yaw.Sum, -100.0f, 100.0f);

    DEBUG_SET(DEBUG_PSAS, 2, saturateToInt16(liftCoef * 100.0f)); //!< Lift coefficient [unit:0.01]
}

uint8_t FAST_CODE_NOINLINE psasHandleMode(void)
{
    bool isPSAS = isFixedWing() &&
                  FLIGHT_MODE(PSAS_MODE) &&
                  !FLIGHT_MODE(FAILSAFE_MODE);
    if (isPSAS) {
        if (!isActivePSAS) {
            // Convert the last PID sums to PSAS percent. The servo mixer
            // consumes Acro as pidData.Sum * PID_SERVO_MIXER_SCALING (0.7)
            // and PSAS as psasData.Sum * (SERVO_MIXER_INPUT_RANGE /
            // PSAS_OUTPUT_RANGE) (5), both in ±500. Matching them at the
            // mixer input gives psasPercent = pidSum * 0.7 / 5 = pidSum * 0.14.
            const float pidToPsasPercent = PID_SERVO_MIXER_SCALING
                                         * PSAS_OUTPUT_RANGE / SERVO_MIXER_INPUT_RANGE;
            float lastPidSum[XYZ_AXIS_COUNT];
            for (int axis = FD_ROLL; axis <= FD_YAW; ++axis) {
                lastPidSum[axis] = pidData[axis].Sum * pidToPsasPercent;
                pidData[axis].P = 0;
                pidData[axis].I = 0;
                pidData[axis].D = 0;
                pidData[axis].F = 0;
                pidData[axis].S = 0;
                pidData[axis].Sum = 0;
            }
            // If the pilot selected OFF while PSAS was inactive, drop any held
            // trim before the first update so it is not re-applied and decayed.
            // With entryMode != OFF, the entry offset below then overwrites it
            // with the PID-derived value; TRIMMING_FIX and TRIMMING_ADJUSTMENT
            // keep their output only when entryMode is OFF.
            psasTrimmingClearOutputIfOff();
            const psasTrimEntryMode_e entryMode = getPsasTrimmingEntryMode();
            if (entryMode == PSAS_TRIM_ENTRY_ALWAYS
                || (entryMode == PSAS_TRIM_ENTRY_FIRST && !hasEnteredPsasOnce)) {
                psasTrimmingApplyEntryOffset(lastPidSum, pidPassDeflection);
                hasEnteredPsasOnce = true;
            }
            isActivePSAS = true;
        }

        psasTrimmingUpdate();
        psasUpdate(currentPsasProfile);

        return PSAS_WORK;
    } else if (isActivePSAS) {
        memset(&psasData, 0, sizeof(psasData));
        psasFiltersReset();
        psasTrimmingClearOutputIfOff();
        psasTrimmingResetStickFilters();
        isActivePSAS = false;
        isLiftCoefValid = false;
        validLiftCoefTime = 0.0f;
        return PSAS_FINISHED;
    }
    return PSAS_OFF;
}
#endif
