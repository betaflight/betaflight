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
#include <string.h>
#include <math.h>

#include "platform.h"

#include "build/build_config.h"
#include "build/debug.h"

#include "common/axis.h"
#include "common/filter.h"

#include "config/config.h"
#include "config/config_reset.h"
#include "config/simplified_tuning.h"

#include "drivers/sound_beeper.h"
#include "drivers/time.h"

#include "fc/controlrate_profile.h"
#include "fc/core.h"
#include "fc/rc.h"
#include "fc/rc_controls.h"
#include "fc/runtime_config.h"

#include "flight/autopilot.h"
#include "flight/gps_rescue.h"
#include "flight/imu.h"
#include "flight/launch_wing.h"
#include "flight/mixer.h"

#include "io/gps.h"

#include "pg/autopilot.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"

#include "pg/autopilot.h"

#include "sensors/acceleration.h"
#include "sensors/battery.h"
#include "sensors/gyro.h"
#include "sensors/pitot.h"

#include "pid.h"

typedef enum {
    LEVEL_MODE_OFF = 0,
    LEVEL_MODE_R,
    LEVEL_MODE_RP,
} levelMode_e;

const char pidNames[] =
    "ROLL;"
    "PITCH;"
    "YAW;"
    "LEVEL;"
    "MAG;";

FAST_DATA_ZERO_INIT uint32_t targetPidLooptime;
FAST_DATA_ZERO_INIT pidAxisData_t pidData[XYZ_AXIS_COUNT];
FAST_DATA_ZERO_INIT pidRuntime_t pidRuntime;

#if defined(USE_THROTTLE_BOOST)
FAST_DATA_ZERO_INIT float throttleBoost;
pt1Filter_t throttleLpf;
#endif

PG_REGISTER_WITH_RESET_TEMPLATE(pidConfig_t, pidConfig, PG_PID_CONFIG, 4);

#ifndef DEFAULT_PID_PROCESS_DENOM
#define DEFAULT_PID_PROCESS_DENOM       1
#endif

#ifdef USE_RUNAWAY_TAKEOFF
PG_RESET_TEMPLATE(pidConfig_t, pidConfig,
    .pid_process_denom = DEFAULT_PID_PROCESS_DENOM,
    .runaway_takeoff_prevention = true,
    .runaway_takeoff_deactivate_throttle = 20,  // throttle level % needed to accumulate deactivation time
    .runaway_takeoff_deactivate_delay = 500,    // Accumulated time (in milliseconds) before deactivation in successful takeoff
);
#else
PG_RESET_TEMPLATE(pidConfig_t, pidConfig,
    .pid_process_denom = DEFAULT_PID_PROCESS_DENOM,
);
#endif

#ifdef USE_ACRO_TRAINER
#define ACRO_TRAINER_LOOKAHEAD_RATE_LIMIT 500.0f  // Max gyro rate for lookahead time scaling
#define ACRO_TRAINER_SETPOINT_LIMIT       1000.0f // Limit the correcting setpoint
#endif // USE_ACRO_TRAINER

#define CRASH_RECOVERY_DETECTION_DELAY_US 1000000  // 1 second delay before crash recovery detection is active after entering a self-level mode

#define LAUNCH_CONTROL_YAW_ITERM_LIMIT 50 // yaw iterm windup limit when launch mode is "FULL" (all axes)

#ifdef USE_ACC
#define IS_AXIS_IN_ANGLE_MODE(i) (pidRuntime.axisInAngleMode[(i)])
#else
#define IS_AXIS_IN_ANGLE_MODE(i) false
#endif // USE_ACC

#ifdef USE_CHIRP
#define CHIRP_SETTLE_TIME_US 750000 // 750 ms
#endif // USE_CHIRP

// Current upstream uses version 12 without adrcProfile_t. The b9/ADRC-029 line uses wrapped
// version 0 with the ADRC fields. Version 13 is intentionally new to both lineages so an upgrade
// resets PID profiles instead of copying either incompatible layout into this merged structure.
// Version 14 (b11): pidProfiles is ONE parameter group holding an array of PID_PROFILE_COUNT elements, and pgLoad()
// restores it with a single memcpy. Growing pidProfile_t therefore changes the element stride, so a blob saved by
// a build with a smaller element mis-aligns profiles 2..4 and feeds profile 1's new tail with bytes of the old
// profile 2. b11-exp2..exp8 grew the element (260 -> 262 -> 264 -> 268 bytes) while keeping version 13; that was
// wrong. Any change to sizeof(pidProfile_t) MUST bump this version: the profiles then reset to defaults on
// upgrade instead of loading corrupted. (Upstream master is at 12; 13 was the PR's own bump.)
// Version 15: the PR line drops ADRC-032 (adrc_zeta_*), which moves adrc_sat_z3_inhibit; a version-14 blob from
// the b11 tester build must reset, not load shifted.
// Upstream's chirp_repeat (2026-09-27) sits ahead of the ADRC tail and moves it, but the version stays 15: the PG
// version is a 4-bit field (0..15, a 16 wraps to 0), 15 is the ceiling, and no build with the pre-chirp_repeat
// version-15 layout was ever released (it existed only as the PR head of 2026-09-26/27).
// Version 1: upstream #15546 (2026-10-10) inserts four wing fields ahead of the chirp block, so the element grows
// 268 -> 274 bytes - and this time version-15 builds with the 268-byte element are in testers' hands (the PR head
// and the mp1/mp2 tester builds), so they have to reset. 15 is the ceiling of the 4-bit field and 16 would wrap to
// 0, which the b9 line used; 1 is the next number no ADRC build and no upstream build of this EEPROM_CONF_VERSION
// (11, 12, 13) has carried. Upstream #15830 (2026-10-19) bumped master to 13 for the same #15546 stride change; 13
// is also what earlier ADRC builds of this PR carried with their own layout, so 1 stays. The final number is for
// the maintainers.
// Version 2: master inserted tpa_max_pitot_speed before yaw_type. Even where the
// structure size stays the same, a version-1 blob would restore the wrong yaw type.
PG_REGISTER_ARRAY_WITH_RESET_FN(pidProfile_t, PID_PROFILE_COUNT, pidProfiles, PG_PID_PROFILE, 2);

void resetPidProfile(pidProfile_t *pidProfile)
{
    RESET_CONFIG(pidProfile_t, pidProfile,
        .pid = {
            [PID_ROLL] =  PID_ROLL_DEFAULT,
            [PID_PITCH] = PID_PITCH_DEFAULT,
            [PID_YAW] =   PID_YAW_DEFAULT,
            [PID_LEVEL] = { 50, 75, 75, 50, 0 },
            // Unused since heading hold moved to the autopilot yaw controller (ap_yaw_p).
            // The slot stays to keep the MSP_PID array length and the stored pidProfile
            // layout unchanged.
            [PID_MAG] =   { 40, 0, 0, 0, 0 },
        },
        .pidSumLimit = PIDSUM_LIMIT,
        .pidSumLimitYaw = PIDSUM_LIMIT_YAW,
        .yaw_lowpass_hz = 100,
        .dterm_notch_hz = 0,
        .dterm_notch_cutoff = 0,
        .itermWindup = 80,         // sets iTerm limit to this percentage below pidSumLimit
        .pidAtMinThrottle = PID_STABILISATION_ON,
        .angle_limit = 60,
        .pid_type = PID_TYPE_CLASSIC,
        .feedforward_transition = 0,
        .yawRateAccelLimit = 0,
        .rateAccelLimit = 0,
        .anti_gravity_gain = 80,
        .crash_time = 500,          // ms
        .crash_delay = 0,           // ms
        .crash_recovery_angle = 10, // degrees
        .crash_recovery_rate = 100, // degrees/second
        .crash_dthreshold = 50,     // degrees/second/second
        .crash_gthreshold = 400,    // degrees/second
        .crash_setpoint_threshold = 350, // degrees/second
        .crash_recovery = PID_CRASH_RECOVERY_OFF, // off by default
        .horizon_limit_degrees = 135,
        .horizon_ignore_sticks = false,
        .crash_limit_yaw = 200,
        .itermLimit = 400,
        .throttle_boost = 5,
        .throttle_boost_cutoff = 15,
        .iterm_rotation = false,
        .iterm_relax = ITERM_RELAX_RP,
        .iterm_relax_cutoff = ITERM_RELAX_CUTOFF_DEFAULT,
        .iterm_relax_type = ITERM_RELAX_SETPOINT,
        .acro_trainer_angle_limit = 20,
        .acro_trainer_lookahead_ms = 50,
        .acro_trainer_debug_axis = FD_ROLL,
        .acro_trainer_gain = 75,
        .dterm_lpf1_static_hz = DTERM_LPF1_DYN_MIN_HZ_DEFAULT,
            // NOTE: dynamic lpf is enabled by default so this setting is actually
            // overridden and the static lowpass 1 is disabled. We can't set this
            // value to 0 otherwise Configurator versions 10.4 and earlier will also
            // reset the lowpass filter type to PT1 overriding the desired Butterworth setting.
        .dterm_lpf2_static_hz = DTERM_LPF2_HZ_DEFAULT,   // second Dterm LPF ON by default
        .dterm_lpf1_type = FILTER_PT1,
        .dterm_lpf2_type = FILTER_PT1,
        .dterm_lpf1_dyn_min_hz = DTERM_LPF1_DYN_MIN_HZ_DEFAULT,
        .dterm_lpf1_dyn_max_hz = DTERM_LPF1_DYN_MAX_HZ_DEFAULT,
        .launchControlMode = LAUNCH_CONTROL_MODE_PITCHONLY,
        .launchControlThrottlePercent = 20,
        .launchControlAngleLimit = 0,
        .launchControlGain = 40,
        .launchControlAllowTriggerReset = true,
        .thrustLinearization = 0,
        .d_max = D_MAX_DEFAULT,
        .d_max_gain = 0,
        .d_max_advance = 35,
        .motor_output_limit = 100,
        .auto_profile_cell_count = AUTO_PROFILE_CELL_COUNT_STAY,
        .profileName = { 0 },
        .dyn_idle_min_rpm = 0,
        .dyn_idle_p_gain = 50,
        .dyn_idle_i_gain = 50,
        .dyn_idle_d_gain = 50,
        .dyn_idle_max_increase = 150,
        .feedforward_averaging = FEEDFORWARD_AVERAGING_2_POINT,
        .feedforward_max_rate_limit = 90,
        .feedforward_smooth_factor = 65,
        .feedforward_jitter_factor = 7,
        .feedforward_boost = 15,
        .dterm_lpf1_dyn_expo = 5,
        .level_race_mode = false,
        .vbat_sag_compensation = 0,
        .simplified_pids_mode = PID_SIMPLIFIED_TUNING_RPY,
        .simplified_master_multiplier = SIMPLIFIED_TUNING_DEFAULT,
        .simplified_roll_pitch_ratio = SIMPLIFIED_TUNING_DEFAULT,
        .simplified_i_gain = SIMPLIFIED_TUNING_DEFAULT,
        .simplified_d_gain = SIMPLIFIED_TUNING_D_DEFAULT,
        .simplified_pi_gain = SIMPLIFIED_TUNING_DEFAULT,
        .simplified_d_max_gain = SIMPLIFIED_TUNING_D_DEFAULT,
        .simplified_feedforward_gain = SIMPLIFIED_TUNING_DEFAULT,
        .simplified_pitch_pi_gain = SIMPLIFIED_TUNING_DEFAULT,
        .simplified_dterm_filter = true,
        .simplified_dterm_filter_multiplier = SIMPLIFIED_TUNING_DEFAULT,
        .anti_gravity_cutoff_hz = 5,
        .anti_gravity_p_gain = 100,
        .tpa_mode = TPA_MODE_D,
        .tpa_rate = 65,
        .tpa_breakpoint = 1350,
        .angle_feedforward_smoothing_ms = 80,
        .angle_earth_ref = 100,
        .horizon_delay_ms = 500, // 500ms time constant on any increase in horizon strength
        .tpa_low_rate = 20,
        .tpa_low_breakpoint = 1050,
        .tpa_low_always = 0,
        .ez_landing_threshold = 25,
        .ez_landing_limit = 15,
        .ez_landing_speed = 50,
        .spa_center = { 0, 0, 0 },
        .spa_width = { 0, 0, 0 },
        .spa_mode = { 0, 0, 0 },
        .landing_disarm_threshold = 0, // relatively safe values are around 100
        .feedforward_yaw_hold_gain = 15,  // zero disables; 15-20 is OK for 5in
        .feedforward_yaw_hold_time = 100,  // a value of 100 is a time constant of about 100ms, and is OK for a 5in; smaller values decay faster, eg for smaller props
        .tpa_curve_type = TPA_CURVE_CLASSIC,
        .tpa_curve_stall_throttle = 30,
        .tpa_curve_pid_thr0 = 200,
        .tpa_curve_pid_thr100 = 70,
        .tpa_curve_expo = 20,
        .speed_curve_vref = 20,      // Reference speed value which has optimal plane settins m/s
        .speed_curve_power = 20,     // Hyperbolic curves power *0.1
        .speed_curve_min = 25,       // Hyperbolic curves minimum *0.01
        .speed_curve_max = 200,      // Hyperbolic curves maximum *0.01
        .tpa_speed_type = TPA_SPEED_BASIC,
        .tpa_speed_basic_delay = 1000,
        .tpa_speed_basic_gravity = 50,
        .tpa_speed_adv_prop_pitch = 370,
        .tpa_speed_adv_mass = 1000,
        .tpa_speed_adv_drag_k = 1000,
        .tpa_speed_adv_thrust = 2000,
        .tpa_speed_max_voltage = 2520,
        .tpa_speed_pitch_offset = 0,
        .tpa_max_pitot_speed = 40,    // maximal wings speed m/s for PITOT_AIRSPEED and GPS_SPEED tpa_speed_curve_source settings
        .yaw_type = YAW_TYPE_RUDDER,
        .angle_pitch_offset = 0,
        .chirp_lag_freq_hz = 3,
        .chirp_lead_freq_hz = 30,
        .chirp_amplitude_roll = 230,
        .chirp_amplitude_pitch = 230,
        .chirp_amplitude_yaw = 180,
        .chirp_frequency_start_deci_hz = 2,
        .chirp_frequency_end_deci_hz = 6000,
        .chirp_time_seconds = 20,
        .chirp_repeat = 1,
        .adrc_ground_wc = 10,           // b11 default (D1): low wc while the liftoff gate is closed
        .adrc_wc_ramp_ms = 100,
        .adrc_ground_dgain = 40,        // b11 default (D1): cap non-binding at ground wc 10 on the flown tunes
        .adrc_b0_scale_min = 100,
        .adrc_sat_z3_inhibit = 0,
    );
#ifdef USE_ADRC
    adrcResetProfile(&pidProfile->adrc);
#endif
}

static bool isTpaActive(tpaMode_e tpaMode, term_e term) {
    switch (tpaMode) {
    case TPA_MODE_PD:
        return term == TERM_P || term == TERM_D;
    case TPA_MODE_D:
        return term == TERM_D;
#ifdef USE_WING
    case TPA_MODE_PDS:
        return term == TERM_P || term == TERM_D || term == TERM_S;
#endif
    default:
        return false;
    }
}

void pgResetFn_pidProfiles(pidProfile_t *pidProfiles)
{
    for (int i = 0; i < PID_PROFILE_COUNT; i++) {
        resetPidProfile(&pidProfiles[i]);
    }
}

// Scale factors to make best use of range with D_LPF debugging, aiming for max +/-16K as debug values are 16 bit
#define D_LPF_RAW_SCALE 25
#define D_LPF_PRE_TPA_SCALE 10

void pidSetItermAccelerator(float newItermAccelerator)
{
    pidRuntime.itermAccelerator = newItermAccelerator;
}

bool pidOsdAntiGravityActive(void)
{
    return (pidRuntime.itermAccelerator > pidRuntime.antiGravityOsdCutoff);
}

void pidStabilisationState(pidStabilisationState_e pidControllerState)
{
    pidRuntime.pidStabilisationEnabled = (pidControllerState == PID_STABILISATION_ON) ? true : false;
}

const angle_index_t rcAliasToAngleIndexMap[] = { AI_ROLL, AI_PITCH };

void pidResetIterm(void)
{
    for (int axis = 0; axis < 3; axis++) {
        pidData[axis].I = 0.0f;
#ifdef USE_ADRC
        adrcResetState(&pidRuntime.adrc, axis);
#endif
    }
    // Liftoff-gate state is intentionally not reset here: pidResetIterm() also fires mid-flight
    // (launch control trigger, 3D motor reversal), where force-closing the gate would wrongly cut
    // the ESO's b0*u feedback while still airborne. See adrcResetGate(), reached from a
    // controller-disabled epoch through adrcResetAll(), or directly from pidInitConfig() on a
    // disarmed pid_type change.
}

#ifdef USE_WING
// Without a voltage reading the throttle is taken at its face value, not as no thrust at all.
static float wingBatteryThrottleFactor(void)
{
    const uint16_t voltage = getBatteryVoltageLatest();
    if (pidRuntime.tpaSpeed.maxVoltage > 0.0f && voltage > 0) {
        return constrainf(voltage / 100.0f / pidRuntime.tpaSpeed.maxVoltage, 0.0f, 1.0f);
    }
    return 1.0f;
}

static float calcWingThrottle(void)
{
    return getMotorOutputRms() * wingBatteryThrottleFactor();
}

static float calcWingAcceleration(float throttle, float pitchAngleRadians)
{
    const tpaSpeedParams_t *tpa = &pidRuntime.tpaSpeed;

    const float thrust = (throttle * throttle - throttle * tpa->speed * tpa->inversePropMaxSpeed) * tpa->twr * G_ACCELERATION;
    const float drag = tpa->speed * tpa->speed * tpa->dragMassRatio;
    const float gravity = G_ACCELERATION * sin_approx(pitchAngleRadians);

    return thrust - drag + gravity;
}

static float calcWingTpaArgument(void)
{
    float tpaArgument = 1.0f;
    if (pidRuntime.tpaSpeed.tpaSpeedType == TPA_SPEED_BASIC ||
        pidRuntime.tpaSpeed.tpaSpeedType == TPA_SPEED_ADVANCED) {
        const float t = calcWingThrottle();
        const float pitchRadians = DECIDEGREES_TO_RADIANS(attitude.values.pitch);
        const float rollRadians = DECIDEGREES_TO_RADIANS(attitude.values.roll);

        DEBUG_SET(DEBUG_TPA, 1, lrintf(attitude.values.roll));   //!< Attitude Roll [unit:0.1deg]
        DEBUG_SET(DEBUG_TPA, 2, lrintf(attitude.values.pitch));  //!< Attitude Pitch [unit:0.1deg]
        DEBUG_SET(DEBUG_TPA, 3, lrintf(t * 1000.0f));            //!< Wing Throttle [unit:0.001]

        // pitchRadians is always -90 to 90 degrees. The bigger the ABS(pitch) the less portion of pitchOffset is needed.
        // If ABS(roll) > 90 degrees - flying inverted, then negative portion of pitchOffset is needed.
        // If ABS(roll) ~ 90 degrees - flying sideways, no pitchOffset is applied.
        const float correctedPitchAnge = pitchRadians + cos_approx(pitchRadians) * cos_approx(rollRadians) * pidRuntime.tpaSpeed.pitchOffset;

        const float a = calcWingAcceleration(t, correctedPitchAnge);

        pidRuntime.tpaSpeed.speed += a * pidRuntime.dT;
        pidRuntime.tpaSpeed.speed = MAX(0.0f, pidRuntime.tpaSpeed.speed);
        tpaArgument = constrainf(pidRuntime.tpaSpeed.speed / pidRuntime.tpaSpeed.maxSpeed, 0.0f, 1.0f);
    } else if (pidRuntime.tpaSpeed.tpaSpeedType == TPA_SPEED_PITOT) {
#ifdef USE_PITOT
        if (sensors(SENSOR_PITOT) && pitotIsCalibrated()) {
            pidRuntime.tpaSpeed.speed = MAX(pitot.airspeed, 0.0f) * 0.01f;
            tpaArgument = constrainf(pidRuntime.tpaSpeed.speed / pidRuntime.tpaSpeed.maxSpeed, 0.0f, 1.0f);
        } else {
            pidRuntime.tpaSpeed.speed = pidRuntime.tpaSpeed.maxSpeed * 0.5f;
            tpaArgument = 1.0f;
        }
#else
        pidRuntime.tpaSpeed.speed = pidRuntime.tpaSpeed.maxSpeed * 0.5f;
        tpaArgument = 1.0f;
#endif
    }

    DEBUG_SET(DEBUG_TPA, 4, lrintf(pidRuntime.tpaSpeed.speed * 10.0f));  //!< Estimated Airspeed [unit:0.1m/s]
    DEBUG_SET(DEBUG_TPA, 5, lrintf(tpaArgument * 1000.0f));              //!< TPA Argument [unit:0.001]

    return tpaArgument;
}

static void updateStermTpaFactor(int axis, float tpaFactor)
{
    float tpaFactorSterm = tpaFactor;
    if (pidRuntime.tpaCurveType == TPA_CURVE_HYPERBOLIC ||
        pidRuntime.tpaCurveType == TPA_CURVE_VREF) {
        const float maxSterm = tpaFactorSterm * (float)currentPidProfile->pid[axis].S * S_TERM_SCALE;
        if (maxSterm > 1.0f) {
            tpaFactorSterm *=  1.0f / maxSterm;
        }
    }
    pidRuntime.tpaFactorSterm[axis] = tpaFactorSterm;
}

static void updateStermTpaFactors(void) {
    for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
        float tpaFactor = pidRuntime.tpaFactor;
        if (i == FD_YAW && currentPidProfile->yaw_type == YAW_TYPE_DIFF_THRUST) {
            tpaFactor = pidRuntime.tpaFactorYaw;
        }
        updateStermTpaFactor(i, tpaFactor);
    }
}
#endif // USE_WING

static float wingAdjustSetpoint(float currentPidSetpoint, int axis)
{
#ifdef USE_WING
    float adjustedSetpoint = currentPidSetpoint;
    if (!IS_AXIS_IN_ANGLE_MODE(axis)) {
        const bool skipYaw = axis == FD_YAW && currentPidProfile->yaw_type == YAW_TYPE_DIFF_THRUST;
        if (pidRuntime.tpaFactorSterm[axis] > 0.0f && pidRuntime.tpaFactor > 0.0f && !skipYaw) {
            adjustedSetpoint = currentPidSetpoint * pidRuntime.tpaFactorSterm[axis] / pidRuntime.tpaFactor;
        }
    }

    DEBUG_SET(DEBUG_WING_SETPOINT, 2 * axis, lrintf(currentPidSetpoint));    //!< [index:0,2,4] Setpoint ({roll|pitch|yaw}) [unit:dps]
    DEBUG_SET(DEBUG_WING_SETPOINT, 2 * axis + 1, lrintf(adjustedSetpoint));  //!< [index:1,3,5] Adjusted Setpoint ({roll|pitch|yaw}) [unit:dps]
    return adjustedSetpoint;
#else
    UNUSED(axis);
    return currentPidSetpoint;
#endif // USE_WING
}

static float getTpaFactorClassic(float tpaArgument)
{
    static bool isTpaLowFaded = false;
    bool isThrottlePastTpaLowBreakpoint = (tpaArgument >= pidRuntime.tpaLowBreakpoint || pidRuntime.tpaLowBreakpoint <= 0.01f);
    float tpaRate = 0.0f;
    if (isThrottlePastTpaLowBreakpoint || isTpaLowFaded) {
        tpaRate = pidRuntime.tpaMultiplier * fmaxf(tpaArgument - pidRuntime.tpaBreakpoint, 0.0f);
        if (!pidRuntime.tpaLowAlways && !isTpaLowFaded) {
            isTpaLowFaded = true;
        }
    } else {
        tpaRate = pidRuntime.tpaLowMultiplier * (pidRuntime.tpaLowBreakpoint - tpaArgument);
    }

    return 1.0f - tpaRate;
}

void pidUpdateTpaFactor(float throttle)
{
    throttle = constrainf(throttle, 0.0f, 1.0f);
    float tpaFactor;

#ifdef USE_WING
    const float tpaArgument = isFixedWing() ?  calcWingTpaArgument() : throttle;
#else
    const float tpaArgument = throttle;
#endif

#ifdef USE_ADVANCED_TPA
    switch (pidRuntime.tpaCurveType) {
    case TPA_CURVE_HYPERBOLIC:
        tpaFactor = pwlInterpolate(&pidRuntime.tpaCurvePwl, tpaArgument);
        break;
#ifdef USE_WING
    case TPA_CURVE_VREF: {
        if (isFixedWing()) {
            float arg = constrainf(pidRuntime.tpaSpeed.speed / pidRuntime.tpaSpeed.refSpeed,
                                   pidRuntime.refSpeedCurveArgMin, pidRuntime.refSpeedCurveArgMax);
            tpaFactor = pwlInterpolate(&pidRuntime.tpaCurvePwl, arg);
        } else {
            tpaFactor = getTpaFactorClassic(tpaArgument);
        }
        break;
    }
#endif
    case TPA_CURVE_CLASSIC:
    default:
        tpaFactor = getTpaFactorClassic(tpaArgument);
    }
#else
    tpaFactor = getTpaFactorClassic(tpaArgument);
#endif

    DEBUG_SET(DEBUG_TPA, 0, lrintf(tpaFactor * 1000));  //!< TPA Factor [unit:0.001]
    pidRuntime.tpaFactor = tpaFactor;

#ifdef USE_WING
    switch (currentPidProfile->yaw_type) {
    case YAW_TYPE_DIFF_THRUST:
        pidRuntime.tpaFactorYaw = getTpaFactorClassic(tpaArgument);
        break;
    case YAW_TYPE_RUDDER:
    default:
        pidRuntime.tpaFactorYaw = pidRuntime.tpaFactor;
        break;
    }
    updateStermTpaFactors();
#endif // USE_WING
}

void pidUpdateAntiGravityThrottleFilter(float throttle)
{
    static float previousThrottle = 0.0f;
    const float throttleInv = 1.0f - throttle;
    float throttleDerivative = fabsf(throttle - previousThrottle) * pidRuntime.pidFrequency;
    DEBUG_SET(DEBUG_ANTI_GRAVITY, 0, lrintf(throttleDerivative * 100));  //!< Throttle Derivative [unit:0.01]
    throttleDerivative *= throttleInv * throttleInv;
    // generally focus on the low throttle period
    if (throttle > previousThrottle) {
        throttleDerivative *= throttleInv * 0.5f;
        // when increasing throttle, focus even more on the low throttle range
    }
    previousThrottle = throttle;
    throttleDerivative = pt2FilterApply(&pidRuntime.antiGravityLpf, throttleDerivative);
    // lower cutoff suppresses peaks relative to troughs and prolongs the effects
    // PT2 smoothing of throttle derivative.
    // 6 is a typical value for the peak boost factor with default cutoff of 6Hz
    DEBUG_SET(DEBUG_ANTI_GRAVITY, 1, lrintf(throttleDerivative * 100));  //!< Throttle Derivative Smoothed [unit:0.01]
    pidRuntime.antiGravityThrottleD = throttleDerivative;
}

#ifdef USE_ACRO_TRAINER
void pidAcroTrainerInit(void)
{
    pidRuntime.acroTrainerAxisState[FD_ROLL] = 0;
    pidRuntime.acroTrainerAxisState[FD_PITCH] = 0;
}
#endif // USE_ACRO_TRAINER

#ifdef USE_THRUST_LINEARIZATION
// Compensate motor command for a non-linear (~quadratic) motor thrust response.
// Uses a 2nd-order Taylor expansion of ArduPilot's MOT_THST_EXPO model:
//   c(x) = x * (1 + e * (1-x) * (1 + e * (1-2x)))
// where e = thrustLinearization (0..1.5, scaled from the 0..150 CLI value).
// This matches the small-e Taylor series of (1-e)*m + e*m^2 to second order,
// so thrust_linear ≈ MOT_THST_EXPO * 100 and ArduPilot's per-prop recommendations
// (≈55 for 5", ≈65 for 10", ≈75 for 20"+) port directly.
//
// The 2nd-order term flips sign at x=0.5, dropping the curve's slope at full
// throttle from 1.0 to (1 - e + e^2). This prevents the current cubic shape
// from going tangent to identity at x=1 and softens the motor's natural
// steepening near the top of the throttle range.
//
// Cost: 4 mults, 2 adds, 2 subs per motor (no sqrt). Called per-motor per loop.
float pidApplyThrustLinearization(float motorOutput)
{
    const float e = pidRuntime.thrustLinearization;
    const float inv = 1.0f - motorOutput;
    motorOutput *= 1.0f + e * inv * (1.0f + e * (inv - motorOutput));
    return motorOutput;
}

// Inverse of the curve above, applied to base throttle so hover throttle is
// preserved when thrust linearization is active. Expanding c⁻¹(y) as a Taylor
// series in e gives c⁻¹(y) = y - e·y·(1-y) + 0·e² + O(e³): the e² coefficient
// vanishes by algebraic cancellation, so this two-term expression is accurate
// to second order in e — matching the forward — and is cheaper than dividing
// by the full forward multiplier.
float pidCompensateThrustLinearization(float throttle)
{
    if (pidRuntime.thrustLinearization != 0.0f) {
        const float e = pidRuntime.thrustLinearization;
        throttle *= 1.0f - e * (1.0f - throttle);
    }
    return throttle;
}
#endif

#if defined(USE_ACC)
// Calculate strength of horizon leveling; 0 = none, 1.0 = most leveling
STATIC_UNIT_TESTED FAST_CODE_NOINLINE float calcHorizonLevelStrength(void)
{
    const float currentInclination = MAX(abs(attitude.values.roll), abs(attitude.values.pitch)) * 0.1f;
    // 0 when level, 90 when vertical, 180 when inverted (degrees):
    float absMaxStickDeflection = MAX(fabsf(getRcDeflection(FD_ROLL)), fabsf(getRcDeflection(FD_PITCH)));
    // 0-1, smoothed if RC smoothing is enabled

    float horizonLevelStrength = MAX((pidRuntime.horizonLimitDegrees - currentInclination) * pidRuntime.horizonLimitDegreesInv, 0.0f);
    // 1.0 when attitude is 'flat', 0 when angle is equal to, or greater than, horizonLimitDegrees
    horizonLevelStrength *= MAX((pidRuntime.horizonLimitSticks - absMaxStickDeflection) * pidRuntime.horizonLimitSticksInv, pidRuntime.horizonIgnoreSticks);
    // use the value of horizonIgnoreSticks to enable/disable this effect.
    // value should be 1.0 at center stick, 0.0 at max stick deflection:
    horizonLevelStrength *= pidRuntime.horizonGain;

    if (pidRuntime.horizonDelayMs) {
        const float horizonLevelStrengthSmoothed = pt1FilterApply(&pidRuntime.horizonSmoothingPt1, horizonLevelStrength);
        horizonLevelStrength = MIN(horizonLevelStrength, horizonLevelStrengthSmoothed);
    }
    return horizonLevelStrength;
    // 1 means full levelling, 0 means none
}

// Use the FAST_CODE_NOINLINE directive to avoid this code from being inlined into ITCM RAM to avoid overflow.
// The impact is possibly slightly slower performance on F7/H7 but they have more than enough
// processing power that it should be a non-issue.
#if defined(USE_WING) && (defined(USE_ALTITUDE_HOLD) || defined(USE_POSITION_HOLD))
// Altitude hold flies a wing's pitch, the pitch stick setting its climb rate, and position hold
// its roll while the roll stick is centred.
static bool wingAutopilotFliesAxis(int axis)
{
    switch (axis) {
#ifdef USE_ALTITUDE_HOLD
    case FD_PITCH:
        return FLIGHT_MODE(ALT_HOLD_MODE) && autopilotThrottleValid();
#endif
#ifdef USE_POSITION_HOLD
    case FD_ROLL:
        return FLIGHT_MODE(POS_HOLD_MODE) && isAutopilotInControl();
#endif
    default:
        return false;
    }
}
#endif

STATIC_UNIT_TESTED FAST_CODE_NOINLINE float pidLevel(int axis, const pidProfile_t *pidProfile, const rollAndPitchTrims_t *angleTrim,
                                                        float currentPidSetpoint, float horizonLevelStrength)
{
    // Applies only to axes that are in Angle mode
    // We now use Acro Rates, transformed into the range +/- 1, to provide setpoints
    float angleLimit = pidProfile->angle_limit;
    float angleFeedforward = 0.0f;
    // if user changes rates profile, update the max setpoint for angle mode
    const float maxSetpointRateInv = 1.0f / getMaxRcRate(axis);

#ifdef USE_FEEDFORWARD
    angleFeedforward = angleLimit * getFeedforward(axis) * pidRuntime.angleFeedforwardGain * maxSetpointRateInv;
    //  angle feedforward must be heavily filtered, at the PID loop rate, with limited user control over time constant
    // it MUST be very delayed to avoid early overshoot and being too aggressive
    angleFeedforward = pt3FilterApply(&pidRuntime.angleFeedforwardPt3[axis], angleFeedforward);
#endif

    float angleTarget = angleLimit * currentPidSetpoint * maxSetpointRateInv;
    // use acro rates for the angle target in both horizon and angle modes, converted to -1 to +1 range using maxRate

#ifdef USE_WING
    // the wing's zero-lift trim: every angle a wing is commanded rides on top of it
    const float pitchTrimDeg = (axis == FD_PITCH) ? (float)pidProfile->angle_pitch_offset / 10.0f : 0.0f;
    angleTarget += pitchTrimDeg;
#endif // USE_WING

#ifdef USE_GPS_RESCUE
    if (FLIGHT_MODE(GPS_RESCUE_MODE)) {
        angleTarget = autopilotAngle[axis]; // autopilotAngle in degrees
        angleLimit = (float)autopilotConfig()->maxAngle;
        angleFeedforward = 0.0f;
    }
#endif
#if defined(USE_POSITION_HOLD) && !defined(USE_WING)
    if (FLIGHT_MODE(POS_HOLD_MODE)) {
        angleFeedforward = 0.0f; // otherwise the lag of the PT3 carries recent stick inputs into the hold
        if (isAutopilotInControl()) {
            // sticks are not deflected
            angleTarget = autopilotAngle[axis]; // autopilotAngle in degrees
            angleLimit = 85.0f; // allow autopilot to use whatever angle it needs to stop
        }
        // limit pilot requested angle to max autopilot angle to avoid excess speed
        angleLimit = fminf((float)autopilotConfig()->maxAngle, angleLimit);
    }
#endif

#if defined(USE_WING) && defined(USE_LAUNCH_WING)
    if (FLIGHT_MODE(LAUNCH_MODE)) {
        // angleTarget currently holds the pilot's own stick-derived target, so
        // the handover factor blends straight onto it.
        const float launchTarget = autopilotAngle[axis] + pitchTrimDeg;
        const float handover = launchWingHandoverFactor();
        angleTarget = launchTarget + (angleTarget - launchTarget) * handover;
        angleLimit = fmaxf(angleLimit, fabsf(launchTarget));
        angleFeedforward *= handover;
    }
#endif

#if defined(USE_WING) && (defined(USE_ALTITUDE_HOLD) || defined(USE_POSITION_HOLD))
    if (wingAutopilotFliesAxis(axis)) {
        angleTarget = autopilotAngle[axis] + pitchTrimDeg;
        angleLimit = fmaxf(angleLimit, fabsf(angleTarget));
        angleFeedforward = 0.0f;
    }
#endif

    angleTarget = constrainf(angleTarget, -angleLimit, angleLimit);

    const float currentAngle = (attitude.raw[axis] - angleTrim->raw[axis]) / 10.0f; // stepped at 500hz with some 4ms flat spots
    const float errorAngle = angleTarget - currentAngle;
    float angleRate = errorAngle * pidRuntime.angleGain + angleFeedforward;

    // minimise cross-axis wobble due to faster yaw responses than roll or pitch, and make co-ordinated yaw turns
    // by compensating for the effect of yaw on roll while pitched, and on pitch while rolled
    // earthRef code here takes about 76 cycles, if conditional on angleEarthRef it takes about 100.  sin_approx costs most of those cycles.
    float sinAngle = sin_approx(DEGREES_TO_RADIANS(pidRuntime.angleTarget[axis == FD_ROLL ? FD_PITCH : FD_ROLL]));
    sinAngle *= (axis == FD_ROLL) ? -1.0f : 1.0f; // must be negative for Roll
    const float earthRefGain = FLIGHT_MODE(GPS_RESCUE_MODE | ALT_HOLD_MODE) ? 1.0f : pidRuntime.angleEarthRef;
    angleRate += pidRuntime.angleYawSetpoint * sinAngle * earthRefGain;
    pidRuntime.angleTarget[axis] = angleTarget;  // set target for alternate axis to current axis, for use in preceding calculation

#if defined(USE_WING) && defined(USE_ALTITUDE_HOLD)
    if (axis == FD_PITCH && FLIGHT_MODE(ALT_HOLD_MODE)) {
        angleRate += autopilotGetTurnPitchRateDps();
    }
#endif

    // smooth final angle rate output to clean up attitude signal steps (500hz), GPS steps (10 or 100hz), RC steps etc
    // this filter runs at ATTITUDE_CUTOFF_HZ, currently 50hz, so GPS roll may be a bit steppy
    angleRate = pt3FilterApply(&pidRuntime.attitudeFilter[axis], angleRate);

    if (FLIGHT_MODE(ANGLE_MODE| GPS_RESCUE_MODE | POS_HOLD_MODE | LAUNCH_MODE)) {
        currentPidSetpoint = angleRate;
    } else {
        // can only be HORIZON mode - crossfade Angle rate and Acro rate
        currentPidSetpoint = currentPidSetpoint * (1.0f - horizonLevelStrength) + angleRate * horizonLevelStrength;
    }

    //logging
    if (axis == FD_ROLL) {
        DEBUG_SET(DEBUG_ANGLE_MODE, 0, lrintf(angleTarget * 10.0f));                        //!< Angle Target (roll) [unit:0.1deg]
        DEBUG_SET(DEBUG_ANGLE_MODE, 1, lrintf(errorAngle * pidRuntime.angleGain * 10.0f));  //!< Angle Error Rate (roll) [unit:0.1dps]
        DEBUG_SET(DEBUG_ANGLE_MODE, 2, lrintf(angleFeedforward * 10.0f));                   //!< Angle Feedforward Rate (roll) [unit:0.1dps]
        DEBUG_SET(DEBUG_ANGLE_MODE, 3, lrintf(currentAngle * 10.0f));                       //!< Current Angle (roll) [unit:0.1deg]

#ifdef USE_CHIRP
        DEBUG_SET(DEBUG_CHIRP, 4, lrintf(currentAngle * 10.0f));  //!< Current Angle (roll) [unit:0.1deg]
        DEBUG_SET(DEBUG_CHIRP, 5, lrintf(angleTarget * 10.0f));   //!< Angle Target (roll) [unit:0.1deg]
        DEBUG_SET(DEBUG_CHIRP, 6, 0);                             //!< Current Angle (pitch) [unit:0.1deg]
        DEBUG_SET(DEBUG_CHIRP, 7, 0);                             //!< Angle Target (pitch) [unit:0.1deg]
#endif // USE_CHIRP

        DEBUG_SET(DEBUG_ANGLE_TARGET, 0, lrintf(angleTarget * 10.0f));  //!< Angle Target (roll) [unit:0.1deg]
        DEBUG_SET(DEBUG_ANGLE_TARGET, 1, lrintf(sinAngle * 10.0f));     //!< Earth Reference Sine (roll) [unit:0.1]
        // debug ANGLE_TARGET 2 is yaw attenuation
        DEBUG_SET(DEBUG_ANGLE_TARGET, 3, lrintf(currentAngle * 10.0f));  //!< Current Angle (roll) [unit:0.1deg]
#ifdef USE_CHIRP
    } else if (axis == FD_PITCH) {
        DEBUG_SET(DEBUG_CHIRP, 6, lrintf(currentAngle * 10.0f));  //!< Current Angle (pitch) [unit:0.1deg]
        DEBUG_SET(DEBUG_CHIRP, 7, lrintf(angleTarget * 10.0f));   //!< Angle Target (pitch) [unit:0.1deg]
#endif // USE_CHIRP
    }

    DEBUG_SET(DEBUG_CURRENT_ANGLE, axis, lrintf(currentAngle * 10.0f));  //!< [index:0..2] Current Angle ({roll|pitch|yaw}) [unit:0.1deg]
    return currentPidSetpoint;
}

static FAST_CODE_NOINLINE void handleCrashRecovery(
    const pidCrashRecovery_e crash_recovery, const rollAndPitchTrims_t *angleTrim,
    const int axis, const timeUs_t currentTimeUs, const float gyroRate, float *currentPidSetpoint, float *errorRate)
{
    if (pidRuntime.inCrashRecoveryMode && cmpTimeUs(currentTimeUs, pidRuntime.crashDetectedAtUs) > pidRuntime.crashTimeDelayUs) {
        if (crash_recovery == PID_CRASH_RECOVERY_BEEP) {
            BEEP_ON;
        }
        if (axis == FD_YAW) {
            *errorRate = constrainf(*errorRate, -pidRuntime.crashLimitYaw, pidRuntime.crashLimitYaw);
        } else {
            // on roll and pitch axes calculate currentPidSetpoint and errorRate to level the aircraft to recover from crash
            if (sensors(SENSOR_ACC)) {
                // errorAngle is deviation from horizontal
                const float errorAngle =  -(attitude.raw[axis] - angleTrim->raw[axis]) / 10.0f;
                *currentPidSetpoint = errorAngle * pidRuntime.angleGain;
                *errorRate = *currentPidSetpoint - gyroRate;
            }
        }
        // reset iterm, since accumulated error before crash is now meaningless
        // and iterm windup during crash recovery can be extreme, especially on yaw axis
        pidData[axis].I = 0.0f;
        if (cmpTimeUs(currentTimeUs, pidRuntime.crashDetectedAtUs) > pidRuntime.crashTimeLimitUs
            || (getMotorMixRange() < 1.0f
                   && fabsf(gyro.gyroADCf[FD_ROLL]) < pidRuntime.crashRecoveryRate
                   && fabsf(gyro.gyroADCf[FD_PITCH]) < pidRuntime.crashRecoveryRate
                   && fabsf(gyro.gyroADCf[FD_YAW]) < pidRuntime.crashRecoveryRate)) {
            if (sensors(SENSOR_ACC)) {
                // check aircraft nearly level
                if (abs(attitude.raw[FD_ROLL] - angleTrim->raw[FD_ROLL]) < pidRuntime.crashRecoveryAngleDeciDegrees
                   && abs(attitude.raw[FD_PITCH] - angleTrim->raw[FD_PITCH]) < pidRuntime.crashRecoveryAngleDeciDegrees) {
                    pidRuntime.inCrashRecoveryMode = false;
                    BEEP_OFF;
                }
            } else {
                pidRuntime.inCrashRecoveryMode = false;
                BEEP_OFF;
            }
        }
    }
}

static FAST_CODE_NOINLINE void detectAndSetCrashRecovery(
    const pidCrashRecovery_e crash_recovery, const int axis,
    const timeUs_t currentTimeUs, const float delta, const float errorRate)
{
    // if crash recovery is on and accelerometer enabled and there is no gyro overflow, then check for a crash
    // no point in trying to recover if the crash is so severe that the gyro overflows
    if ((crash_recovery || FLIGHT_MODE(GPS_RESCUE_MODE)) && !gyroOverflowDetected()) {
        if (ARMING_FLAG(ARMED)) {
            if (getMotorMixRange() >= 1.0f && !pidRuntime.inCrashRecoveryMode
                && fabsf(delta) > pidRuntime.crashDtermThreshold
                && fabsf(errorRate) > pidRuntime.crashGyroThreshold
                && fabsf(getSetpointRate(axis)) < pidRuntime.crashSetpointThreshold) {
                if (crash_recovery == PID_CRASH_RECOVERY_DISARM) {
                    setArmingDisabled(ARMING_DISABLED_CRASH_DETECTED);
                    disarm(DISARM_REASON_CRASH_PROTECTION);
                } else {
                    pidRuntime.inCrashRecoveryMode = true;
                    pidRuntime.crashDetectedAtUs = currentTimeUs;
                }
            }
            if (pidRuntime.inCrashRecoveryMode && cmpTimeUs(currentTimeUs, pidRuntime.crashDetectedAtUs) < pidRuntime.crashTimeDelayUs && (fabsf(errorRate) < pidRuntime.crashGyroThreshold
                || fabsf(getSetpointRate(axis)) > pidRuntime.crashSetpointThreshold)) {
                pidRuntime.inCrashRecoveryMode = false;
                BEEP_OFF;
            }
        } else if (pidRuntime.inCrashRecoveryMode) {
            pidRuntime.inCrashRecoveryMode = false;
            BEEP_OFF;
        }
    }
}
#endif // USE_ACC

#ifdef USE_ACRO_TRAINER

int acroTrainerSign(float x)
{
    return x > 0 ? 1 : -1;
}

// Acro Trainer - Manipulate the setPoint to limit axis angle while in acro mode
// There are three states:
// 1. Current angle has exceeded limit
//    Apply correction to return to limit (similar to pidLevel)
// 2. Future overflow has been projected based on current angle and gyro rate
//    Manage the setPoint to control the gyro rate as the actual angle  approaches the limit (try to prevent overshoot)
// 3. If no potential overflow is detected, then return the original setPoint

// Use the FAST_CODE_NOINLINE directive to avoid this code from being inlined into ITCM RAM. We accept the
// performance decrease when Acro Trainer mode is active under the assumption that user is unlikely to be
// expecting ultimate flight performance at very high loop rates when in this mode.
static FAST_CODE_NOINLINE float applyAcroTrainer(int axis, const rollAndPitchTrims_t *angleTrim, float setPoint)
{
    float ret = setPoint;

    if (!FLIGHT_MODE(ANGLE_MODE  | HORIZON_MODE | GPS_RESCUE_MODE | ALT_HOLD_MODE | POS_HOLD_MODE)) {
        bool resetIterm = false;
        float projectedAngle = 0;
        const int setpointSign = acroTrainerSign(setPoint);
        const float currentAngle = (attitude.raw[axis] - angleTrim->raw[axis]) / 10.0f;
        const int angleSign = acroTrainerSign(currentAngle);

        if ((pidRuntime.acroTrainerAxisState[axis] != 0) && (pidRuntime.acroTrainerAxisState[axis] != setpointSign)) {  // stick has reversed - stop limiting
            pidRuntime.acroTrainerAxisState[axis] = 0;
        }

        // Limit and correct the angle when it exceeds the limit
        if ((fabsf(currentAngle) > pidRuntime.acroTrainerAngleLimit) && (pidRuntime.acroTrainerAxisState[axis] == 0)) {
            if (angleSign == setpointSign) {
                pidRuntime.acroTrainerAxisState[axis] = angleSign;
                resetIterm = true;
            }
        }

        if (pidRuntime.acroTrainerAxisState[axis] != 0) {
            ret = constrainf(((pidRuntime.acroTrainerAngleLimit * angleSign) - currentAngle) * pidRuntime.acroTrainerGain, -ACRO_TRAINER_SETPOINT_LIMIT, ACRO_TRAINER_SETPOINT_LIMIT);
        } else {

        // Not currently over the limit so project the angle based on current angle and
        // gyro angular rate using a sliding window based on gyro rate (faster rotation means larger window.
        // If the projected angle exceeds the limit then apply limiting to minimize overshoot.
            // Calculate the lookahead window by scaling proportionally with gyro rate from 0-500dps
            float checkInterval = constrainf(fabsf(gyro.gyroADCf[axis]) / ACRO_TRAINER_LOOKAHEAD_RATE_LIMIT, 0.0f, 1.0f) * pidRuntime.acroTrainerLookaheadTime;
            projectedAngle = (gyro.gyroADCf[axis] * checkInterval) + currentAngle;
            const int projectedAngleSign = acroTrainerSign(projectedAngle);
            if ((fabsf(projectedAngle) > pidRuntime.acroTrainerAngleLimit) && (projectedAngleSign == setpointSign)) {
                ret = ((pidRuntime.acroTrainerAngleLimit * projectedAngleSign) - projectedAngle) * pidRuntime.acroTrainerGain;
                resetIterm = true;
            }
        }

        if (resetIterm) {
            pidData[axis].I = 0;
        }

        if (axis == pidRuntime.acroTrainerDebugAxis) {
            DEBUG_SET(DEBUG_ACRO_TRAINER, 0, lrintf(currentAngle * 10.0f));           //!< Current Angle (dbg-axis) [unit:0.1deg]
            DEBUG_SET(DEBUG_ACRO_TRAINER, 1, pidRuntime.acroTrainerAxisState[axis]);  //!< Axis State (dbg-axis)
            DEBUG_SET(DEBUG_ACRO_TRAINER, 2, lrintf(ret));                            //!< Setpoint Correction (dbg-axis) [unit:dps]
            DEBUG_SET(DEBUG_ACRO_TRAINER, 3, lrintf(projectedAngle * 10.0f));         //!< Projected Angle (dbg-axis) [unit:0.1deg]
        }
    }

    return ret;
}
#endif // USE_ACRO_TRAINER

static float accelerationLimit(int axis, float currentPidSetpoint)
{
    static float previousSetpoint[XYZ_AXIS_COUNT];
    const float currentVelocity = currentPidSetpoint - previousSetpoint[axis];

    if (fabsf(currentVelocity) > pidRuntime.maxVelocity[axis]) {
        currentPidSetpoint = (currentVelocity > 0) ? previousSetpoint[axis] + pidRuntime.maxVelocity[axis] : previousSetpoint[axis] - pidRuntime.maxVelocity[axis];
    }

    previousSetpoint[axis] = currentPidSetpoint;
    return currentPidSetpoint;
}

static void rotateVector(float v[XYZ_AXIS_COUNT], const float rotation[XYZ_AXIS_COUNT])
{
    // rotate v around rotation vector rotation
    // rotation in radians, all elements must be small
    for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
        int i_1 = (i + 1) % 3;
        int i_2 = (i + 2) % 3;
        float newV = v[i_1] + v[i_2] * rotation[i];
        v[i_2] -= v[i_1] * rotation[i];
        v[i_1] = newV;
    }
}

STATIC_UNIT_TESTED void rotateItermAndAxisError(void)
{
    if (pidRuntime.itermRotation) {
        const float gyroToAngle = pidRuntime.dT * RAD;
        float rotationRads[XYZ_AXIS_COUNT];
        for (int i = FD_ROLL; i <= FD_YAW; i++) {
            rotationRads[i] = gyro.gyroADCf[i] * gyroToAngle;
        }
        if (pidRuntime.itermRotation) {
            float v[XYZ_AXIS_COUNT];
            for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
                v[i] = pidData[i].I;
            }
            rotateVector(v, rotationRads );
            for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
                pidData[i].I = v[i];
            }
        }
    }
}

#if defined(USE_ITERM_RELAX)
STATIC_UNIT_TESTED void applyItermRelax(const int axis, const float iterm,
    const float gyroRate, float *itermErrorRate, float *currentPidSetpoint)
{
    const float setpointLpf = pt1FilterApply(&pidRuntime.windupLpf[axis], *currentPidSetpoint);
    const float setpointHpf = fabsf(*currentPidSetpoint - setpointLpf);

    if (pidRuntime.itermRelax) {
        if (axis < FD_YAW || pidRuntime.itermRelax == ITERM_RELAX_RPY || pidRuntime.itermRelax == ITERM_RELAX_RPY_INC) {
            float itermRelaxThreshold = ITERM_RELAX_SETPOINT_THRESHOLD;
            if (FLIGHT_MODE(ANGLE_MODE)) {
                itermRelaxThreshold *= 0.2f;
            }
            const float itermRelaxFactor = MAX(0, 1 - setpointHpf / itermRelaxThreshold);
            const bool isDecreasingI =
                ((iterm > 0) && (*itermErrorRate < 0)) || ((iterm < 0) && (*itermErrorRate > 0));
            if ((pidRuntime.itermRelax >= ITERM_RELAX_RP_INC) && isDecreasingI) {
                // Do Nothing, use the precalculed itermErrorRate
            } else if (pidRuntime.itermRelaxType == ITERM_RELAX_SETPOINT) {
                *itermErrorRate *= itermRelaxFactor;
            } else if (pidRuntime.itermRelaxType == ITERM_RELAX_GYRO ) {
                *itermErrorRate = fapplyDeadband(setpointLpf - gyroRate, setpointHpf);
            } else {
                *itermErrorRate = 0.0f;
            }

            if (axis == FD_ROLL) {
                DEBUG_SET(DEBUG_ITERM_RELAX, 0, lrintf(setpointHpf));                //!< Setpoint HPF (roll) [unit:dps]
                DEBUG_SET(DEBUG_ITERM_RELAX, 1, lrintf(itermRelaxFactor * 100.0f));  //!< I Relax Factor (roll) [unit:%]
                DEBUG_SET(DEBUG_ITERM_RELAX, 2, lrintf(*itermErrorRate));            //!< Relaxed I Error (roll) [unit:dps]
            }
        }
    }
}
#endif

// landing_disarm_threshold units: suits a controlled autopilot landing, too sensitive for pilot-controlled flight
#define AUTO_LANDING_DISARM_THRESHOLD (70 * 10.0f)

static bool isAutoLandingActive(void)
{
    return autopilotIsLanding() && !isFixedWing() && isBelowLandingAltitude();
}

static FAST_CODE_NOINLINE void disarmOnImpact(float threshold, bool autoLanding)
{
    const bool autopilotOwnsThrottle = autoLanding || FLIGHT_MODE(ALT_HOLD_MODE | GPS_RESCUE_MODE);
    // if, being armed, and after takeoff...
    if (wasThrottleRaised()
        // and, either sticks are centred and throttle zeroed,
        // While an autopilot owns the throttle the pilot's stick says nothing
        // about whether we are landing: it sits low through a controlled
        // descent, and the autopilot can step the throttle hard at any height.
        // Require being near the ground before a jerk can disarm in those
        // modes, and keep the ordinary centred-stick path outside them.
        && (autopilotOwnsThrottle ? isBelowLandingAltitude()
                                  : (getMaxRcDeflectionAbs() < 0.05f && mixerGetRcThrottle() < 0.05f))) {
        // increase sensitivity by 50% in an autopilot landing below landing altitude
        // for more reliable disarm with gentle controlled landings
        const float lowAltitudeSensitivity = autoLanding ? 1.5f : 1.0f;
        // and disarm if jerk exceeds threshold...
        if ((acc.jerkMagnitude * lowAltitudeSensitivity) > threshold) {
            // then disarm
            setArmingDisabled(ARMING_DISABLED_ARM_SWITCH); // NB: need a better message
            disarm(DISARM_REASON_LANDING);
            // note: threshold should be high enough to avoid unwanted disarms in the air on throttle chops, eg around 10
        }
    }
    DEBUG_SET(DEBUG_EZLANDING, 6, lrintf(getMaxRcDeflectionAbs() * 100.0f));  //!< Max Stick Deflection [unit:%]
    DEBUG_SET(DEBUG_EZLANDING, 7, lrintf(acc.jerkMagnitude * 1e3f));          //!< Jerk Magnitude [unit:0.001g/s]
}

#ifdef USE_LAUNCH_CONTROL
#define LAUNCH_CONTROL_MAX_RATE 100.0f
#define LAUNCH_CONTROL_MIN_RATE 5.0f
#define LAUNCH_CONTROL_ANGLE_WINDOW 10.0f  // The remaining angle degrees where rate dampening starts

// Use the FAST_CODE_NOINLINE directive to avoid this code from being inlined into ITCM RAM to avoid overflow.
// The impact is possibly slightly slower performance on F7/H7 but they have more than enough
// processing power that it should be a non-issue.
static FAST_CODE_NOINLINE float applyLaunchControl(int axis, const rollAndPitchTrims_t *angleTrim)
{
    float ret = 0.0f;

    // Scale the rates based on stick deflection only. Fixed rates with a max of 100deg/sec
    // reached at 50% stick deflection. This keeps the launch control positioning consistent
    // regardless of the user's rates.
    if ((axis == FD_PITCH) || (pidRuntime.launchControlMode != LAUNCH_CONTROL_MODE_PITCHONLY)) {
        const float stickDeflection = constrainf(getRcDeflection(axis), -0.5f, 0.5f);
        ret = LAUNCH_CONTROL_MAX_RATE * stickDeflection * 2;
    }

#if defined(USE_ACC)
    // If ACC is enabled and a limit angle is set, then try to limit forward tilt
    // to that angle and slow down the rate as the limit is approached to reduce overshoot
    if ((axis == FD_PITCH) && (pidRuntime.launchControlAngleLimit > 0) && (ret > 0)) {
        const float currentAngle = (attitude.raw[axis] - angleTrim->raw[axis]) / 10.0f;
        if (currentAngle >= pidRuntime.launchControlAngleLimit) {
            ret = 0.0f;
        } else {
            //for the last 10 degrees scale the rate from the current input to 5 dps
            const float angleDelta = pidRuntime.launchControlAngleLimit - currentAngle;
            if (angleDelta <= LAUNCH_CONTROL_ANGLE_WINDOW) {
                ret = scaleRangef(angleDelta, 0, LAUNCH_CONTROL_ANGLE_WINDOW, LAUNCH_CONTROL_MIN_RATE, ret);
            }
        }
    }
#else
    UNUSED(angleTrim);
#endif

    return ret;
}
#endif

static float getTpaFactor(const pidProfile_t *pidProfile, int axis, term_e term)
{
    float tpaFactor = pidRuntime.tpaFactor;

#ifdef USE_WING
    if (axis == FD_YAW) {
        tpaFactor = pidRuntime.tpaFactorYaw;
    }
#else
    UNUSED(axis);
#endif

    const bool tpaActive = isTpaActive(pidProfile->tpa_mode, term);
    switch (term) {
    case TERM_P:
        return tpaActive ? tpaFactor : 1.0f;
    case TERM_D:
        return tpaFactor;
#ifdef USE_WING
    case TERM_S:
        return tpaActive ? pidRuntime.tpaFactorSterm[axis] : 1.0f;
#endif
    default:
        return 1.0f;
    }
}

static float getSterm(int axis, const pidProfile_t *pidProfile, float setpoint)
{
#ifdef USE_WING
    float sTerm = setpoint / getMaxRcRate(axis) * 1000.0f *
        (float)pidProfile->pid[axis].S * S_TERM_SCALE;

    DEBUG_SET(DEBUG_S_TERM, 2 * axis, lrintf(sTerm));  //!< [index:0,2,4] S-Term ({roll|pitch|yaw})
    sTerm *= getTpaFactor(pidProfile, axis, TERM_S);
    DEBUG_SET(DEBUG_S_TERM, 2 * axis + 1, lrintf(sTerm));  //!< [index:1,3,5] S-Term After TPA ({roll|pitch|yaw})

    return sTerm;
#else
    UNUSED(axis);
    UNUSED(pidProfile);
    UNUSED(setpoint);
    return 0.0f;
#endif
}

NOINLINE static void calculateSpaValues(const pidProfile_t *pidProfile)
{
#ifdef USE_WING
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        float currentRate = getSetpointRate(axis);
        pidRuntime.spa[axis] = 1.0f - smoothStepUpTransition(
            fabsf(currentRate), pidProfile->spa_center[axis], pidProfile->spa_width[axis]);
        DEBUG_SET(DEBUG_SPA, axis, lrintf(pidRuntime.spa[axis] * 1000));  //!< [index:0..2] Setpoint PID Attenuation ({roll|pitch|yaw}) [unit:0.001]
    }
#else
    UNUSED(pidProfile);
#endif // USE_WING
}

NOINLINE static void applySpa(int axis, const pidProfile_t *pidProfile)
{
#ifdef USE_WING
    spaMode_e mode = pidProfile->spa_mode[axis];

    if (pidRuntime.axisInAngleMode[axis]) {
        mode = SPA_MODE_OFF;
    }

    switch(mode) {
        case SPA_MODE_PID:
            pidData[axis].P *= pidRuntime.spa[axis];
            pidData[axis].D *= pidRuntime.spa[axis];
            pidData[axis].I *= pidRuntime.spa[axis];
            break;
        case SPA_MODE_I:
            pidData[axis].I *= pidRuntime.spa[axis];
            break;
        case SPA_MODE_PD_I_FREEZE:
            pidData[axis].P *= pidRuntime.spa[axis];
            pidData[axis].D *= pidRuntime.spa[axis];
            break;
        case SPA_MODE_I_FREEZE:
        case SPA_MODE_OFF:
        default:
            break;
    }
#else
    UNUSED(axis);
    UNUSED(pidProfile);
#endif // USE_WING
}

#ifdef USE_ADRC
// FAST_CODE_NOINLINE keeps these out of pidController()'s ITCM-resident body (mirrors the existing
// applyAcroTrainer/applyLaunchControl/handleCrashRecovery pattern above) - they only run for ADRC
// profiles and are not on the hot path for builds that don't use it.
void pidUpdateAdrcAppliedOutput(const pidProfile_t *pidProfile, float axisScale, float yawSumLimit)
{
    if (pidProfile->pid_type != PID_TYPE_ADRC) {
        return;
    }

    // The mixer's authority scale is used as a BINARY signal only: any positive scale means the
    // command reached the motors (proportionally normalized or not), zero/negative/NaN means it
    // did not (motor stop, Crash Flip; the comparison is ordered so NaN also reads as no
    // authority). The proportional factor is deliberately NOT multiplied in: b0 is calibrated in
    // flight with the mixer's proportional normalization inside the loop, so feeding scale*u
    // makes the ESO/z3 restore the "missing" authority and over-gains the loop by 1/scale exactly
    // where scale < 1 - low throttle without airmode. Flight A/B 2026-07-12 (identical tune, only
    // this feedback changed): a sustained 24-26 Hz roll/pitch limit cycle at 10-30% throttle with
    // scale*u, absent with u.
    const bool hasAuthority = axisScale > 0.0f;
    const float appliedYawLimit = yawSumLimit > 0.0f ? yawSumLimit : pidProfile->pidSumLimitYaw;
    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        const float sumLimit = axis == FD_YAW ? appliedYawLimit : pidProfile->pidSumLimit;
        adrcSetAppliedOutput(&pidRuntime.adrc, axis,
            hasAuthority ? constrainf(pidData[axis].Sum, -sumLimit, sumLimit) : 0.0f);
    }
}

// ADRC-033: mixer clipping flag for the observer's z3 growth inhibit; consumed on the next PID
// iteration like the applied output above.
void pidUpdateAdrcMixerSaturation(const pidProfile_t *pidProfile, bool saturated)
{
    if (pidProfile->pid_type != PID_TYPE_ADRC) {
        return;
    }
    adrcSetMixerSaturated(&pidRuntime.adrc, saturated);
}

static FAST_CODE_NOINLINE void updateAdrcSharedState(const pidProfile_t *pidProfile)
{
    if (pidProfile->pid_type == PID_TYPE_ADRC) {
        // A disarm->arm rising edge starts a fresh ADRC epoch (ADRC-017; see adrc.c) - the
        // stabilisation-disabled reset branch below is dead code at stock pid_at_min_throttle=ON.
        adrcUpdateArmTransition(&pidRuntime.adrc, ARMING_FLAG(ARMED));
        adrcUpdatePerLoopState(&pidRuntime.adrc, &pidProfile->adrc, pidRuntime.dT);
    }
}

// See updateAdrcSharedState() above for why this is FAST_CODE_NOINLINE. Applies the ADRC control
// law for one axis, overwriting classic PID's P/I/D output for that axis.
static FAST_CODE_NOINLINE void applyAdrcControl(int axis, float gyroRate, float currentPidSetpoint,
    const pidProfile_t *pidProfile, bool yawSpinRecoveryActive, bool crashRecoveryActive)
{
    const float adrcSumLimit = (axis == FD_YAW) ? pidProfile->pidSumLimitYaw : pidProfile->pidSumLimit;
    const adrcOutput_t adrcOutput = adrcApplyControlWithRecovery(&pidRuntime.adrc, axis, gyroRate,
        currentPidSetpoint, pidRuntime.dT, adrcSumLimit, yawSpinRecoveryActive, crashRecoveryActive);
    pidData[axis].P = adrcOutput.P;
    pidData[axis].I = adrcOutput.I;
    pidData[axis].D = adrcOutput.D;
}

#endif

// Betaflight pid controller, which will be maintained in the future with additional features specialised for current (mini) multirotor usage.
// Based on 2DOF reference design (matlab)
void FAST_CODE pidController(const pidProfile_t *pidProfile, timeUs_t currentTimeUs)
{
    static float previousGyroRateDterm[XYZ_AXIS_COUNT];
    static float previousRawGyroRateDterm[XYZ_AXIS_COUNT];

    calculateSpaValues(pidProfile);

#ifdef USE_YAW_SPIN_RECOVERY
    const bool yawSpinActive = gyroYawSpinDetected();
#ifdef USE_ADRC
    // ADRC recovery handling extends one loop past the detector clearing; see adrc.c.
    const bool adrcYawSpinRecoveryActiveThisLoop = adrcLatchYawSpinRecovery(&pidRuntime.adrc, yawSpinActive);
#endif
#endif

    const bool launchControlActive = isLaunchControlActive();

#if defined(USE_ACC)
    static timeUs_t levelModeStartTimeUs = 0;
    static bool crashRecoveryGuardActive = false; // set on entering a self-level mode, so levelModeStartTimeUs is only compared while fresh
    static bool prevLevelMode = false;
    static bool prevExternalAngleRequest = false;
    const rollAndPitchTrims_t *angleTrim = &accelerometerConfig()->accelerometerTrims;
    float horizonLevelStrength = 0.0f;

    const bool isExternalAngleModeRequest = FLIGHT_MODE(GPS_RESCUE_MODE)
#ifdef USE_ALTITUDE_HOLD
                || FLIGHT_MODE(ALT_HOLD_MODE) // todo - check if this is needed
#endif
#ifdef USE_POSITION_HOLD
                || FLIGHT_MODE(POS_HOLD_MODE)
#endif
#if defined(USE_WING) && defined(USE_LAUNCH_WING)
                || FLIGHT_MODE(LAUNCH_MODE)
#endif
                ;
    levelMode_e levelMode;
    const bool isLevelMode = FLIGHT_MODE(ANGLE_MODE | HORIZON_MODE | GPS_RESCUE_MODE | LAUNCH_MODE);
    if (isLevelMode) {
        if (pidRuntime.levelRaceMode && !isExternalAngleModeRequest) {
            levelMode = LEVEL_MODE_R;
        } else {
            levelMode = LEVEL_MODE_RP;
        }

        // Guard crash recovery for a short time after entering a self-level mode,
        // or whenever GPS Rescue etc. takes over.
        if (!prevLevelMode || (isExternalAngleModeRequest && !prevExternalAngleRequest)) {
            levelModeStartTimeUs = currentTimeUs;
            crashRecoveryGuardActive = true;
        } else if (crashRecoveryGuardActive && cmpTimeUs(currentTimeUs, levelModeStartTimeUs) > CRASH_RECOVERY_DETECTION_DELAY_US) {
            crashRecoveryGuardActive = false;
        }

        // Calc horizonLevelStrength if needed
        if (FLIGHT_MODE(HORIZON_MODE)) {
            horizonLevelStrength = calcHorizonLevelStrength();
        }
    } else {
        levelMode = LEVEL_MODE_OFF;
        crashRecoveryGuardActive = false;
    }

    prevLevelMode = isLevelMode;
    prevExternalAngleRequest = isExternalAngleModeRequest;
#else
    UNUSED(pidProfile);
    UNUSED(currentTimeUs);
    levelMode_e levelMode = LEVEL_MODE_OFF;
#endif

    // Anti Gravity
    // Write the scaled value into a local variable. Do not scale pidRuntime.antiGravityThrottleD in place.
    // Only pidUpdateAntiGravityThrottleFilter() writes a new filter output to it.
    // If the filter does not get an input, a scale in place increases the value on each loop (see #15910).
    float antiGravityThrottleD = 0.0f;
    if (pidRuntime.antiGravityEnabled) {
        antiGravityThrottleD = pidRuntime.antiGravityThrottleD * pidRuntime.antiGravityGain;
        // used later to increase pTerm
        pidRuntime.itermAccelerator = antiGravityThrottleD * ANTIGRAVITY_KI;
    } else {
        // Clear the value. If anti-gravity is enabled again during crash flip, it then starts from zero.
        pidRuntime.antiGravityThrottleD = 0.0f;
        pidRuntime.itermAccelerator = 0.0f;
    }
    DEBUG_SET(DEBUG_ANTI_GRAVITY, 2, lrintf((1 + (pidRuntime.itermAccelerator / pidRuntime.pidCoefficient[FD_PITCH].Ki)) * 1000));  //!< I Gain Multiplier (pitch) [unit:0.001]
    // amount of antigravity added relative to user's pitch iTerm coefficient
    // used later to increase iTerm

    // Precalculate gyro delta for D-term here, this allows loop unrolling
    float gyroRateDterm[XYZ_AXIS_COUNT];
    for (int axis = FD_ROLL; axis <= FD_YAW; ++axis) {
        gyroRateDterm[axis] = gyro.gyroADCf[axis];

        // Log the unfiltered D for ROLL and PITCH
        if (debugMode == DEBUG_D_LPF && axis != FD_YAW) {
            const float delta = (previousRawGyroRateDterm[axis] - gyroRateDterm[axis]) * pidRuntime.pidFrequency / D_LPF_RAW_SCALE;
            previousRawGyroRateDterm[axis] = gyroRateDterm[axis];
            DEBUG_SET(DEBUG_D_LPF, axis, lrintf(delta));  //!< [index:0..1] Unfiltered D Delta ({roll|pitch}) [unit:25dps2]
        }

        gyroRateDterm[axis] = pidRuntime.dtermNotchApplyFn((filter_t *) &pidRuntime.dtermNotch[axis], gyroRateDterm[axis]);
        gyroRateDterm[axis] = pidRuntime.dtermLowpassApplyFn((filter_t *) &pidRuntime.dtermLowpass[axis], gyroRateDterm[axis]);
        gyroRateDterm[axis] = pidRuntime.dtermLowpass2ApplyFn((filter_t *) &pidRuntime.dtermLowpass2[axis], gyroRateDterm[axis]);
    }

    rotateItermAndAxisError();

    const bool autoLanding = isAutoLandingActive();
    if (pidRuntime.useEzDisarm) {
        disarmOnImpact(pidRuntime.landingDisarmThreshold, autoLanding);
    } else if (autoLanding) {
        disarmOnImpact(AUTO_LANDING_DISARM_THRESHOLD, autoLanding);
    }

#ifdef USE_CHIRP

    static bool shouldChirpAxisToggle = false;
    static bool chirpModePrev = false;
    static timeUs_t chirpSettleUntilUs = 0;

    float chirp = 0.0f;
    float sinarg = 0.0f;
    float fchirp = 0.0f;

    const bool chirpModeNow = FLIGHT_MODE(CHIRP_MODE);
    const bool chirpStarting = chirpModeNow && !chirpModePrev;

    chirpModePrev = chirpModeNow;

    if (chirpStarting) {
        phaseCompReset(&pidRuntime.chirpFilter);
        pidRuntime.chirpRepeatsRemaining = (pidRuntime.chirpRepeat > 0) ? (pidRuntime.chirpRepeat - 1) : 0;
        pidRuntime.chirpSeriesIsFinished = false;
        chirpSettleUntilUs = 0;
    }
    if (chirpModeNow) {
        shouldChirpAxisToggle = true;  // advance chirp axis on next !CHIRP_MODE
        // let drone settle between chirp repeats
        if (chirpSettleUntilUs != 0) {
            if (cmpTimeUs(currentTimeUs, chirpSettleUntilUs) >= 0) {
                chirpSettleUntilUs = 0;
                chirpReset(&pidRuntime.chirp);
                phaseCompReset(&pidRuntime.chirpFilter);
            }
        } else {
            // update chirp signal
            if (chirpUpdate(&pidRuntime.chirp)) {
                const bool chirpAxisInAngleMode = (pidRuntime.chirpAxis < FD_YAW) &&
                                                  (levelMode == LEVEL_MODE_RP || (levelMode == LEVEL_MODE_R && pidRuntime.chirpAxis == FD_ROLL));

                fchirp = pidRuntime.chirp.fchirp;
                sinarg = pidRuntime.chirp.sinarg;

                /*
                * excite axes based on flightmodes, changing flightmodes mid chirp
                * will lead to a 90° phase shift in the excitation signal
                */
                if (chirpAxisInAngleMode) {
                    chirp = sin_approx(sinarg);
                } else {
                    // use cosine so that the angle will oscillate around 0 (integral of gyro)
                    chirp = cos_approx(sinarg);
                    // frequencies below 1 Hz will lead to the same angle magnitude as at 1 Hz (integral of gyro)
                    if (fchirp < 1.0f) chirp *= fchirp;
                }
            } else if (pidRuntime.chirp.isFinished) {
                if (pidRuntime.chirpRepeatsRemaining > 0) {
                    pidRuntime.chirpRepeatsRemaining--;
                    chirpSettleUntilUs = currentTimeUs + CHIRP_SETTLE_TIME_US;
                } else {
                    pidRuntime.chirpSeriesIsFinished = true;
                }
            }
        }
    } else {
        if (shouldChirpAxisToggle) {
            // toggle chirp signal logic and increment to next axis for next run
            shouldChirpAxisToggle = false;
            pidRuntime.chirpAxis = (++pidRuntime.chirpAxis > FD_YAW) ? FD_ROLL : pidRuntime.chirpAxis;
            // reset chirp signal generator
            chirpReset(&pidRuntime.chirp);
            chirpSettleUntilUs = 0;
            pidRuntime.chirpRepeatsRemaining = 0;
            pidRuntime.chirpSeriesIsFinished = false;
            phaseCompReset(&pidRuntime.chirpFilter);
        }
    }

    // input / excitation shaping
    float chirpFiltered  = phaseCompApply(&pidRuntime.chirpFilter, chirp);

    // debug channels for offline system identification / autotune analysis
    // 0: sinarg phase (0…2π scaled to ±32k) — enables offline chirp signal reconstruction
    // 1: active chirp axis (0 = roll, 1 = pitch, 2 = yaw, -1 = inactive)
    // 2: instantaneous chirp frequency in deci-Hz — maps time to frequency for spectral analysis
    // 3: raw chirp excitation × 1000 (before phase comp filter) — reference signal for cross-correlation
    DEBUG_SET(DEBUG_CHIRP, 0, lrintf(5.0e3f * sinarg));                                   //!< Chirp Phase [unit:0.0002rad]
    DEBUG_SET(DEBUG_CHIRP, 1, FLIGHT_MODE(CHIRP_MODE) ? (int)pidRuntime.chirpAxis : -1);  //!< Chirp Axis
    DEBUG_SET(DEBUG_CHIRP, 2, lrintf(10.0f * pidRuntime.chirp.fchirp));                   //!< Chirp Frequency [unit:0.1Hz]
    DEBUG_SET(DEBUG_CHIRP, 3, lrintf(1.0e3f * chirp));                                    //!< Chirp Excitation [unit:0.001]

#endif // USE_CHIRP

#ifdef USE_ADRC
    // Shared (not per-axis) ADRC state - liftoff gate and throttle-scaled b0 - must be updated once
    // per loop, before the per-axis loop below, so every axis reads consistent state this iteration.
    updateAdrcSharedState(pidProfile);
#if defined(USE_ACC)
    // Latch recovery for the whole PID iteration. handleCrashRecovery() can clear the global flag
    // on the first axis when the craft has recovered, but every axis must still use the same
    // zero-disturbance-I policy for this final recovery iteration.
    bool adrcCrashRecoveryActiveThisLoop = pidRuntime.inCrashRecoveryMode;
#endif
#endif

    // ----------PID controller----------
    for (flight_dynamics_index_t axis = FD_ROLL; axis <= FD_YAW; ++axis) {

#ifdef USE_CHIRP
        float currentChirp = 0.0f;
        if(axis == pidRuntime.chirpAxis){
            currentChirp = pidRuntime.chirpAmplitude[axis] * chirpFiltered;
        }
#endif // USE_CHIRP

        float currentPidSetpoint = getSetpointRate(axis);
        if (pidRuntime.maxVelocity[axis]) {
            currentPidSetpoint = accelerationLimit(axis, currentPidSetpoint);
        }
        // Yaw control is GYRO based, direct sticks control is applied to rate PID
        // When Race Mode is active PITCH control is also GYRO based in level or horizon mode
#ifdef USE_CHIRP    // when chirp support is compiled in
        currentPidSetpoint += currentChirp;     // add current chirp contribution for system identification (zero when inactive)
#endif // USE_CHIRP

#if defined(USE_ACC)
        pidRuntime.axisInAngleMode[axis] = false;

        if (axis < FD_YAW) {
            if (levelMode == LEVEL_MODE_RP || (levelMode == LEVEL_MODE_R && axis == FD_ROLL)) {
                pidRuntime.axisInAngleMode[axis] = true;
                currentPidSetpoint = pidLevel(axis, pidProfile, angleTrim, currentPidSetpoint, horizonLevelStrength);
            }
        } else { // yaw axis only
            if (levelMode == LEVEL_MODE_RP) {
                // if earth referencing is requested, attenuate yaw axis setpoint when pitched or rolled
                // and send yawSetpoint to Angle code to modulate pitch and roll
                // code cost is 107 cycles when earthRef enabled, 20 otherwise, nearly all in cos_approx
                float earthRefGain = FLIGHT_MODE(GPS_RESCUE_MODE) ? 1.0f : pidRuntime.angleEarthRef;
#ifdef USE_WING
                // the wing autopilot's yaw rate is about the body axis already, and its turn pitch comes from altitude control
                if (isYawFromAutopilot()) {
                    earthRefGain = 0.0f;
                    pidRuntime.angleYawSetpoint = 0.0f;
                }
#endif
                if (earthRefGain) {
                    pidRuntime.angleYawSetpoint = currentPidSetpoint;
                    float maxAngleTargetAbs = earthRefGain * fmaxf( fabsf(pidRuntime.angleTarget[FD_ROLL]), fabsf(pidRuntime.angleTarget[FD_PITCH]) );
                    maxAngleTargetAbs *= (FLIGHT_MODE(HORIZON_MODE)) ? horizonLevelStrength : 1.0f;
                    // reduce compensation whenever Horizon uses less levelling
                    currentPidSetpoint *= cos_approx(DEGREES_TO_RADIANS(maxAngleTargetAbs));
                    DEBUG_SET(DEBUG_ANGLE_TARGET, 2, currentPidSetpoint);  //!< Attenuated Yaw Setpoint [unit:dps]
                }
            }
        }
#endif

        const float currentPidSetpointBeforeWingAdjust = currentPidSetpoint;
        currentPidSetpoint = wingAdjustSetpoint(currentPidSetpoint, axis);

#ifdef USE_ACRO_TRAINER
        if ((axis != FD_YAW) && pidRuntime.acroTrainerActive && !pidRuntime.inCrashRecoveryMode && !launchControlActive) {
            currentPidSetpoint = applyAcroTrainer(axis, angleTrim, currentPidSetpoint);
        }
#endif // USE_ACRO_TRAINER

#ifdef USE_LAUNCH_CONTROL
        if (launchControlActive) {
#if defined(USE_ACC)
            currentPidSetpoint = applyLaunchControl(axis, angleTrim);
#else
            currentPidSetpoint = applyLaunchControl(axis, NULL);
#endif
        }
#endif

        // Handle yaw spin recovery - zero the setpoint on yaw to aid in recovery
        // It's not necessary to zero the set points for R/P because the PIDs will be zeroed below
#ifdef USE_YAW_SPIN_RECOVERY
        if ((axis == FD_YAW) && yawSpinActive) {
            currentPidSetpoint = 0.0f;
        }
#endif // USE_YAW_SPIN_RECOVERY

        // -----calculate error rate
        const float gyroRate = gyro.gyroADCf[axis]; // Process variable from gyro output in deg/sec

        float errorRate = currentPidSetpoint - gyroRate; // r - y
#if defined(USE_ACC)
        handleCrashRecovery(
            pidProfile->crash_recovery, angleTrim, axis, currentTimeUs, gyroRate,
            &currentPidSetpoint, &errorRate);
#ifdef USE_ADRC
        adrcCrashRecoveryActiveThisLoop |= pidRuntime.inCrashRecoveryMode;
#endif
#endif

        const float previousIterm = pidData[axis].I;
        float itermErrorRate = errorRate;

#if defined(USE_ITERM_RELAX)
        if (!launchControlActive && !pidRuntime.inCrashRecoveryMode) {
            applyItermRelax(axis, previousIterm, gyroRate, &itermErrorRate, &currentPidSetpoint);
            errorRate = currentPidSetpoint - gyroRate;
        }
#endif

        // --------low-level gyro-based PID based on 2DOF PID controller. ----------

        // -----calculate P component
        pidData[axis].P = pidRuntime.pidCoefficient[axis].Kp * errorRate * getTpaFactor(pidProfile, axis, TERM_P);
        if (axis == FD_YAW) {
            pidData[axis].P = pidRuntime.ptermYawLowpassApplyFn((filter_t *) &pidRuntime.ptermYawLowpass, pidData[axis].P);
        }

        // -----calculate I component
        float Ki = pidRuntime.pidCoefficient[axis].Ki;
        float itermLimit = pidRuntime.itermLimit; // windup fraction of pidSumLimit

#ifdef USE_LAUNCH_CONTROL
        // if launch control is active override the iterm gains and apply iterm windup protection to all axes
        if (launchControlActive) {
            Ki = pidRuntime.launchControlKi;
        } else
#endif
        {
            // yaw iTerm has it's own limit based on pidSumLimitYaw
            if (axis == FD_YAW) {
                itermLimit = pidRuntime.itermLimitYaw; // windup fraction of pidSumLimitYaw
                // note that this is a stronger limit than previously
                pidRuntime.itermAccelerator = 0.0f; // no antigravity on yaw iTerm
            }
        }

        float iTermChange = (Ki + pidRuntime.itermAccelerator) * pidRuntime.dT * itermErrorRate;
#ifdef USE_WING
        if (pidProfile->spa_mode[axis] != SPA_MODE_OFF) {
            // slowing down I-term change, or even making it zero if setpoint is high enough
            iTermChange *= pidRuntime.spa[axis];
        }
#endif // USE_WING

        pidData[axis].I = constrainf(previousIterm + iTermChange, -itermLimit, itermLimit);

        // -----calculate D component

        float pidSetpointDelta = 0;

#if defined(USE_FEEDFORWARD) && defined(USE_ACC)
        if (FLIGHT_MODE(ANGLE_MODE) && pidRuntime.axisInAngleMode[axis]) {
            // this axis is fully under self-levelling control
            // it will already have stick based feedforward applied in the input to their angle setpoint
            // a simple setpoint Delta can be used to for PID feedforward element for motor lag on these axes
            // however RC steps come in, via angle setpoint
            // and setpoint RC smoothing must have a cutoff half normal to remove those steps completely
            // the RC stepping does not come in via the feedforward, which is very well smoothed already
            // if uncommented, and the forcing to zero is removed, the two following lines will restore PID feedforward to angle mode axes
            // but for now let's see how we go without it (which was the case before 4.5 anyway)
//            pidSetpointDelta = currentPidSetpoint - pidRuntime.previousPidSetpoint[axis];
//            pidSetpointDelta *= pidRuntime.pidFrequency * pidRuntime.angleFeedforwardGain;
            pidSetpointDelta = 0.0f;
        } else {
            // the axis is operating as a normal acro axis, so use normal feedforard from rc.c
            pidSetpointDelta = getFeedforward(axis);
        }
#endif
        pidRuntime.previousPidSetpoint[axis] = currentPidSetpoint; // this is the value sent to blackbox, and used for D-max setpoint

        // Crash detection uses the filtered gyro delta, but ADRC must not depend on the classic
        // D gain merely to calculate it. Classic PID keeps its existing Kd/launch-control gate.
        const bool dTermEnabled = (pidRuntime.pidCoefficient[axis].Kd > 0) && !launchControlActive;
        bool gyroDeltaRequired = dTermEnabled;
#if defined(USE_ACC) && defined(USE_ADRC)
        gyroDeltaRequired |= (pidProfile->pid_type == PID_TYPE_ADRC) && !launchControlActive;
#endif
        float delta = 0.0f;
        if (gyroDeltaRequired) {
            // Divide rate change by dT to get differential (ie dr/dt).
            // dT is fixed and calculated from the target PID loop time
            // This is done to avoid DTerm spikes that occur with dynamically
            // calculated deltaT whenever another task causes the PID
            // loop execution to be delayed.
            delta = - (gyroRateDterm[axis] - previousGyroRateDterm[axis]) * pidRuntime.pidFrequency;
        }

#if defined(USE_ACC)
        if (gyroDeltaRequired && !crashRecoveryGuardActive) {
            detectAndSetCrashRecovery(pidProfile->crash_recovery, axis, currentTimeUs, delta, errorRate);
#ifdef USE_ADRC
            adrcCrashRecoveryActiveThisLoop |= pidRuntime.inCrashRecoveryMode;
#endif
        }
#endif

        // disable D if launch control is active
        if (dTermEnabled) {
            float preTpaD = pidRuntime.pidCoefficient[axis].Kd * delta;

#ifdef USE_D_MAX
            float dMaxMultiplier = 1.0f;
            if (pidRuntime.dMaxPercent[axis] > 1.0f) {
                float dMaxGyroFactor = pt2FilterApply(&pidRuntime.dMaxRange[axis], delta);
                dMaxGyroFactor = fabsf(dMaxGyroFactor) * pidRuntime.dMaxGyroGain;
                const float dMaxSetpointFactor = fabsf(pidSetpointDelta) * pidRuntime.dMaxSetpointGain;
                const float dMaxBoost = fmaxf(dMaxGyroFactor, dMaxSetpointFactor);
                // dMaxBoost starts at zero, and by 1.0 we get Dmax, but it can exceed 1.
                dMaxMultiplier += (pidRuntime.dMaxPercent[axis] - 1.0f) * dMaxBoost;
                dMaxMultiplier = pt2FilterApply(&pidRuntime.dMaxLowpass[axis], dMaxMultiplier);
                // limit the gain to the fraction that DMax is greater than Min
                dMaxMultiplier = MIN(dMaxMultiplier, pidRuntime.dMaxPercent[axis]);
                if (debugMode == DEBUG_D_MAX && (int)axis == gyro.gyroDebugAxis) {
                    DEBUG_SET(DEBUG_D_MAX, 0, lrintf(dMaxGyroFactor * 100));  //!< D Max Gyro Factor (dbg-axis) [unit:%]
                    DEBUG_SET(DEBUG_D_MAX, 1, lrintf(dMaxSetpointFactor * 100));  //!< D Max Setpoint Factor (dbg-axis) [unit:%]
                    DEBUG_SET(DEBUG_D_MAX, 2, lrintf(pidRuntime.pidCoefficient[axis].Kd * dMaxMultiplier * 10 / DTERM_SCALE));  //!< Boosted D (dbg-axis) [unit:0.1]
                    DEBUG_SET(DEBUG_D_MAX, 3, lrintf(dMaxMultiplier * 100));  //!< D Max Multiplier (dbg-axis) [unit:%]
                }
            }

            // Apply the gain that increases D towards Dmax
            preTpaD *= dMaxMultiplier;
#endif

            pidData[axis].D = preTpaD * getTpaFactor(pidProfile, axis, TERM_D);

            // Log the value of D pre application of TPA
            if (axis != FD_YAW) {
                DEBUG_SET(DEBUG_D_LPF, axis - FD_ROLL + 2, lrintf(preTpaD * D_LPF_PRE_TPA_SCALE));  //!< [index:2..3] D Before TPA ({roll|pitch}) [unit:0.1]
            }
        } else {
            pidData[axis].D = 0;
            if (axis != FD_YAW) {
                DEBUG_SET(DEBUG_D_LPF, axis - FD_ROLL + 2, 0);  //!< [index:2..3] D Before TPA ({roll|pitch}) [unit:0.1]
            }
        }

        previousGyroRateDterm[axis] = gyroRateDterm[axis];

#ifdef USE_ADRC
        // Classic PID above always runs (identically to upstream) regardless of pid_type, so its
        // output is simply overwritten here when ADRC is selected instead of being conditionally
        // skipped. This keeps the classic control law's code and behavior untouched.
        if (pidProfile->pid_type == PID_TYPE_ADRC) {
            // The yaw-spin/crash recovery disturbance policy (zeroing the pre-recovery z3 estimate)
            // lives in adrc.c; pid.c only reports which recovery modes are active this loop.
            bool adrcYawSpinRecoveryActive = false;
            bool adrcCrashRecoveryActive = false;
#if defined(USE_YAW_SPIN_RECOVERY)
            adrcYawSpinRecoveryActive = adrcYawSpinRecoveryActiveThisLoop;
#endif
#if defined(USE_ACC)
            adrcCrashRecoveryActive = adrcCrashRecoveryActiveThisLoop;
#endif
            applyAdrcControl(axis, gyroRate, currentPidSetpoint, pidProfile,
                adrcYawSpinRecoveryActive, adrcCrashRecoveryActive);
        }
#endif

        // -----calculate feedforward component
        // no feedforward in launch control
        const float feedforwardGain = launchControlActive ? 0.0f : pidRuntime.pidCoefficient[axis].Kf;
        pidData[axis].F = feedforwardGain * pidSetpointDelta;

#ifdef USE_YAW_SPIN_RECOVERY
        if (yawSpinActive) {
            pidData[axis].I = 0;  // in yaw spin always disable I
            if (axis <= FD_PITCH)  {
                // zero PIDs on pitch and roll leaving yaw P to correct spin
                pidData[axis].P = 0;
                pidData[axis].D = 0;
                pidData[axis].F = 0;
                pidData[axis].S = 0;
            }
        }
#endif // USE_YAW_SPIN_RECOVERY

#ifdef USE_LAUNCH_CONTROL
        // Disable P/I appropriately based on the launch control mode
        if (launchControlActive) {
            // if not using FULL mode then disable I accumulation on yaw as
            // yaw has a tendency to windup. Otherwise limit yaw iterm accumulation.
            const int launchControlYawItermLimit = (pidRuntime.launchControlMode == LAUNCH_CONTROL_MODE_FULL) ? LAUNCH_CONTROL_YAW_ITERM_LIMIT : 0;
            pidData[FD_YAW].I = constrainf(pidData[FD_YAW].I, -launchControlYawItermLimit, launchControlYawItermLimit);

            // for pitch-only mode we disable everything except pitch P/I
            if (pidRuntime.launchControlMode == LAUNCH_CONTROL_MODE_PITCHONLY) {
                pidData[FD_ROLL].P = 0;
                pidData[FD_ROLL].I = 0;
                pidData[FD_YAW].P = 0;
                // don't let I go negative (pitch backwards) as front motors are limited in the mixer
                pidData[FD_PITCH].I = MAX(0.0f, pidData[FD_PITCH].I);
            }
        }
#endif

        // Add P boost from antiGravity when sticks are close to zero
        if (axis != FD_YAW) {
            float agSetpointAttenuator = fabsf(currentPidSetpoint) / 50.0f;
            agSetpointAttenuator = MAX(agSetpointAttenuator, 1.0f);
            // attenuate effect if turning more than 50 deg/s, half at 100 deg/s
            const float antiGravityPBoost = 1.0f + (antiGravityThrottleD / agSetpointAttenuator) * pidRuntime.antiGravityPGain;
            // Anti-gravity P boost is a classic-PID heuristic: under ADRC the observer's
            // disturbance estimate (z3, exposed as the I channel = -z3/b0) already rejects
            // throttle-sag torque, so multiplying the tuned virtual stiffness (kp = wc^2) by the
            // boost only injects a transient overshoot at spool-up/takeoff. Skip it for ADRC
            // profiles; classic PID gets the boost exactly as upstream.
#ifdef USE_ADRC
            if (pidProfile->pid_type != PID_TYPE_ADRC)
#endif
            {
                pidData[axis].P *= antiGravityPBoost;
            }
            if (axis == FD_PITCH) {
                DEBUG_SET(DEBUG_ANTI_GRAVITY, 3, lrintf(antiGravityPBoost * 1000));  //!< P Gain Multiplier (pitch) [unit:0.001]
            }
        }

        pidData[axis].S = getSterm(axis, pidProfile, currentPidSetpointBeforeWingAdjust);
        applySpa(axis, pidProfile);

        // calculating the PID sum
        pidData[axis].Sum = pidData[axis].P + pidData[axis].I + pidData[axis].D + pidData[axis].F + pidData[axis].S;
    }

#if defined(USE_ADRC) && defined(USE_ACC)
    if (pidProfile->pid_type == PID_TYPE_ADRC && adrcCrashRecoveryActiveThisLoop) {
        // ADRC uses the I field to expose -z3/b0. Remove that contribution from both the reported
        // term and the already-calculated actuator command, then keep z3 at zero. This post-pass
        // also covers a crash first detected on pitch/yaw after an earlier axis was calculated.
        for (int axis = FD_ROLL; axis <= FD_YAW; ++axis) {
            const float adrcIterm = pidData[axis].I;
            pidData[axis].I = 0.0f;
            adrcClearDisturbanceEstimate(&pidRuntime.adrc, axis);
            pidData[axis].Sum -= adrcIterm;

            const float adrcSumLimit = (axis == FD_YAW) ? pidProfile->pidSumLimitYaw : pidProfile->pidSumLimit;
            adrcSetAppliedOutput(&pidRuntime.adrc, axis, constrainf(pidData[axis].Sum, -adrcSumLimit, adrcSumLimit));
        }
    }
#endif

#ifdef USE_WING
    // When PASSTHRU_MODE is active - reset all PIDs to zero so the aircraft won't snap out of control
    // because of accumulated PIDs once PASSTHRU_MODE gets disabled.
    bool isFixedWingAndPassthru = isFixedWing() && FLIGHT_MODE(PASSTHRU_MODE);
#endif // USE_WING

#ifdef USE_ADRC
    // Crash Flip owns the motors and may exit through auto-rearm without a disarm. Keep ADRC reset
    // while turtle mode is active so its gate/ESO cannot learn that separate actuator epoch.
    const bool adrcCrashFlipActive = pidProfile->pid_type == PID_TYPE_ADRC && isCrashFlipModeActive();
#endif

    // Disable PID control if at zero throttle or if gyro overflow detected.
    // This may look very innefficient, but it is done on purpose to always show real CPU usage as in flight
    if (!pidRuntime.pidStabilisationEnabled
        || gyroOverflowDetected()
#ifdef USE_WING
        || isFixedWingAndPassthru
#endif
#ifdef USE_ADRC
        || adrcCrashFlipActive
#endif
        ) {
        for (int axis = FD_ROLL; axis <= FD_YAW; ++axis) {
            pidData[axis].P = 0;
            pidData[axis].I = 0;
            pidData[axis].D = 0;
            pidData[axis].F = 0;
            pidData[axis].S = 0;

            pidData[axis].Sum = 0;
        }
#ifdef USE_ADRC
        // Reset ADRC state (per-axis ESO plus the shared liftoff-gate) here. Unlike
        // pidResetIterm(), these are controller-disabled epochs - stabilisation off, gyro
        // overflow, a wing in PASSTHRU_MODE, or Crash Flip, where a separate motor command path
        // owns the craft - so resetting the gate is safe.
        adrcResetAll(&pidRuntime.adrc);
#endif
    } else if (pidRuntime.zeroThrottleItermReset) {
#ifdef USE_ADRC
        // ADRC's I is the published disturbance compensation, not an accumulator.
        // Keep it consistent with Sum and preserve the running ESO at zero throttle.
        if (pidProfile->pid_type != PID_TYPE_ADRC)
#endif
        {
            pidResetIterm();
        }
    }
}

bool crashRecoveryModeActive(void)
{
    return pidRuntime.inCrashRecoveryMode;
}

#ifdef USE_ACRO_TRAINER
void pidSetAcroTrainerState(bool newState)
{
    if (pidRuntime.acroTrainerActive != newState) {
        if (newState) {
            pidAcroTrainerInit();
        }
        pidRuntime.acroTrainerActive = newState;
    }
}
#endif // USE_ACRO_TRAINER

void pidSetAntiGravityState(bool newState)
{
    if (newState != pidRuntime.antiGravityEnabled) {
        // reset the accelerator on state changes
        pidRuntime.itermAccelerator = 0.0f;
    }
    pidRuntime.antiGravityEnabled = newState;
}

bool pidAntiGravityEnabled(void)
{
    return pidRuntime.antiGravityEnabled;
}

#ifdef USE_DYN_LPF
void dynLpfDTermUpdate(float throttle)
{
    if (pidRuntime.dynLpfFilter != DYN_LPF_NONE) {
        float cutoffFreq;
        if (pidRuntime.dynLpfCurveExpo > 0) {
            cutoffFreq = dynLpfCutoffFreq(throttle, pidRuntime.dynLpfMin, pidRuntime.dynLpfMax, pidRuntime.dynLpfCurveExpo);
        } else {
            cutoffFreq = fmaxf(dynThrottle(throttle) * pidRuntime.dynLpfMax, pidRuntime.dynLpfMin);
        }

        switch (pidRuntime.dynLpfFilter) {
        case DYN_LPF_PT1:
            for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
                pt1FilterUpdateCutoff(&pidRuntime.dtermLowpass[axis].pt1Filter, pt1FilterGain(cutoffFreq, pidRuntime.dT));
            }
            break;
        case DYN_LPF_SVF:
            cutoffFreq = MIN(cutoffFreq, 0.475f / pidRuntime.dT); // constrain to be below the nyquist
            for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
                svfLowpassFilterUpdate(&pidRuntime.dtermLowpass[axis].svfLowpassFilter, cutoffFreq, pidRuntime.dT);
            }
            break;
        case DYN_LPF_PT2:
            for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
                pt2FilterUpdateCutoff(&pidRuntime.dtermLowpass[axis].pt2Filter, pt2FilterGain(cutoffFreq, pidRuntime.dT));
            }
            break;
        case DYN_LPF_PT3:
            for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
                pt3FilterUpdateCutoff(&pidRuntime.dtermLowpass[axis].pt3Filter, pt3FilterGain(cutoffFreq, pidRuntime.dT));
            }
            break;
        }
    }
}
#endif

float dynLpfCutoffFreq(float throttle, uint16_t dynLpfMin, uint16_t dynLpfMax, uint8_t expo)
{
    const float expof = expo / 10.0f;
    const float curve = throttle * (1 - throttle) * expof + throttle;
    return (dynLpfMax - dynLpfMin) * curve + dynLpfMin;
}

void pidSetItermReset(bool enabled)
{
    pidRuntime.zeroThrottleItermReset = enabled;
}

#ifdef USE_WING
// The modelled airspeed integrates continuously, including on the bench, so it
// must be cleared on arming or TPA starts the flight attenuating to a speed the
// aircraft does not have.
void pidResetTpaSpeed(void)
{
    pidRuntime.tpaSpeed.speed = 0.0f;
}

float pidGetWingTpaSpeed(void)
{
    return pidRuntime.tpaSpeed.speed;
}

// The speed the TPA model settles at in level flight on a throttle, where its thrust less its
// drag and the pitch offset's share of gravity comes to nothing.
float pidWingTpaSteadySpeed(float throttle)
{
    const tpaSpeedParams_t *tpa = &pidRuntime.tpaSpeed;
    if (tpa->dragMassRatio <= 0.0f) {
        return 0.0f;
    }
    const float t = throttle * wingBatteryThrottleFactor();
    const float b = t * tpa->inversePropMaxSpeed * tpa->twr * G_ACCELERATION;
    const float c = -(t * t * tpa->twr + sin_approx(tpa->pitchOffset)) * G_ACCELERATION;
    return (-b + sqrtf(fmaxf(b * b - 4.0f * tpa->dragMassRatio * c, 0.0f))) / (2.0f * tpa->dragMassRatio);
}
#endif

float pidGetPreviousSetpoint(int axis)
{
    return pidRuntime.previousPidSetpoint[axis];
}

float pidGetDT(void)
{
    return pidRuntime.dT;
}

float pidGetPidFrequency(void)
{
    return pidRuntime.pidFrequency;
}

#ifdef USE_CHIRP
bool  pidChirpIsFinished(void)
{
    return pidRuntime.chirp.isFinished;
}

flight_dynamics_index_t pidChirpGetChirpAxis(void)
{
    return pidRuntime.chirpAxis;
}

uint8_t pidChirpGetRepeatTotal(void)
{
    return pidRuntime.chirpRepeat;
}

uint8_t pidChirpGetRepeatCurrent(void)
{
    return pidRuntime.chirpRepeat - pidRuntime.chirpRepeatsRemaining;
}

bool pidChirpSeriesIsFinished(void)
{
    return pidRuntime.chirpSeriesIsFinished;
}
#endif
