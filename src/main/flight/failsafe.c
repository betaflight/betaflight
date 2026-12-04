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

#include "build/debug.h"

#include "common/axis.h"

#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "pg/rx.h"

#include "drivers/time.h"
#include "drivers/usb_io.h"

#include "config/config.h"
#include "fc/core.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "flight/alt_hold.h"
#include "flight/autopilot.h"
#include "flight/failsafe.h"
#include "flight/flight_plan_nav.h"
#include "flight/gps_rescue.h"
#include "flight/launch_wing.h"
#include "flight/mixer.h"
#include "flight/position.h"

#include "io/beeper.h"

#include "pg/autopilot.h"
#if ENABLE_MAVLINK_GCS_FAILSAFE
#include "pg/mavlink_gcs.h"
#endif

#include "msp/msp_serial.h"

#include "rx/rx.h"

#if ENABLE_MAVLINK_GCS_FAILSAFE
#include "telemetry/mavlink.h"
#endif

#include "flight/pid.h"

/*
 * Usage:
 *
 * failsafeInit() and failsafeReset() must be called before the other methods are used.
 *
 * failsafeInit() and failsafeReset() can be called in any order.
 * failsafeInit() should only be called once.
 *
 * enable() should be called after system initialisation.
 */

static failsafeState_t failsafeState;

PG_REGISTER_WITH_RESET_TEMPLATE(failsafeConfig_t, failsafeConfig, PG_FAILSAFE_CONFIG, 2);

#ifdef USE_RACE_PRO
#define DEFAULT_FAILSAFE_RECOVERY_DELAY 1            // 100ms of valid rx data needed to allow recovery from failsafe and arming block
#else
#define DEFAULT_FAILSAFE_RECOVERY_DELAY 5            // 500ms of valid rx data needed to allow recovery from failsafe and arming block
#endif

#if ENABLE_RESCUE_PLAN
#define FAILSAFE_AUTOPILOT_ENGAGE_GRACE_MS 1000      // core.c engages a staged rescue mission within a cycle; this bounds the wait
#endif

PG_RESET_TEMPLATE(failsafeConfig_t, failsafeConfig,
    .failsafe_throttle = 1000,                           // default throttle off.
    .failsafe_throttle_low_delay = 100,                  // default throttle low delay for "just disarm" on failsafe condition
    .failsafe_delay = 15,                                // 1.5 sec stage 1 period, can regain control on signal recovery, at idle in drop mode
    .failsafe_landing_time = 60,                         // 60 sec allowed in landing phase, if enabled, before disarm
    .failsafe_switch_mode = FAILSAFE_SWITCH_MODE_STAGE1, // default failsafe switch action is identical to rc link loss
    .failsafe_procedure = FAILSAFE_PROCEDURE_DROP_IT,    // default full failsafe procedure is 0: auto-landing
    .failsafe_recovery_delay = DEFAULT_FAILSAFE_RECOVERY_DELAY,
    .failsafe_stick_threshold = 30                       // 30 percent of stick deflection to exit GPS Rescue procedure
);

const char * const failsafeProcedureNames[FAILSAFE_PROCEDURE_COUNT] = {
    "AUTO-LAND",
    "DROP",
#ifdef USE_GPS_RESCUE
    "GPS-RESCUE",
#endif
};

/*
 * Should called when the failsafe config needs to be changed - e.g. a different profile has been selected.
 */
void failsafeReset(void)
{
    failsafeState.rxDataFailurePeriod = failsafeConfig()->failsafe_delay * MILLIS_PER_TENTH_SECOND;
    if (failsafeState.rxDataFailurePeriod < PERIOD_RXDATA_RECOVERY){
        // avoid transients and ensure reliable arming for minimum of PERIOD_RXDATA_RECOVERY (100ms)
        failsafeState.rxDataFailurePeriod = PERIOD_RXDATA_RECOVERY;
    }
    failsafeState.rxDataRecoveryPeriod = failsafeConfig()->failsafe_recovery_delay * MILLIS_PER_TENTH_SECOND;
    if (failsafeState.rxDataRecoveryPeriod < PERIOD_RXDATA_RECOVERY) {
        // PERIOD_RXDATA_RECOVERY (100ms) is the minimum allowed RxData recovery time
        failsafeState.rxDataRecoveryPeriod = PERIOD_RXDATA_RECOVERY;
    }
    failsafeState.validRxDataReceivedAt = 0;
    failsafeState.validRxDataFailedAt = 0;
    failsafeState.throttleLowPeriod = 0;
    failsafeState.landingShouldBeFinishedAt = 0;
    failsafeState.receivingRxDataPeriod = 0;
    failsafeState.receivingRxDataPeriodPreset = failsafeState.rxDataRecoveryPeriod;
    failsafeState.phase = FAILSAFE_IDLE;
    failsafeState.rxLinkState = FAILSAFE_RXLINK_DOWN;
    failsafeState.boxFailsafeSwitchWasOn = false;
    failsafeState.recoveryRequested = false;
#if ENABLE_MAVLINK_GCS_FAILSAFE
    failsafeState.gcsLoss = false;
    failsafeState.gcsLossHandled = false;
#endif
#if ENABLE_RESCUE_PLAN
    failsafeState.autopilotEngageDeadline = 0;
#endif
}

void failsafeInit(void)
{
    failsafeState.events = 0;
    failsafeState.monitoring = false;

    return;
}

failsafePhase_e failsafePhase(void)
{
    return failsafeState.phase;
}

bool failsafeIsMonitoring(void)
{
    return failsafeState.monitoring;
}

bool failsafeIsActive(void) // real or BOXFAILSAFE induced stage 2 failsafe is currently active
{
    return failsafeState.active;
}

void failsafeStartMonitoring(void)
{
    failsafeState.monitoring = true;
}

static bool failsafeShouldHaveCausedLandingByNow(void)
{
    return (millis() > failsafeState.landingShouldBeFinishedAt);
}

static void failsafeStartLandingTime(void)
{
    failsafeState.landingShouldBeFinishedAt = millis() + failsafeConfig()->failsafe_landing_time * MILLIS_PER_SECOND;
}

#if defined(USE_ALTITUDE_HOLD) && !defined(USE_WING)
#define FAILSAFE_LANDING_PROGRESS_CM 50.0f

// an altitude hold landing can take longer than the landing time from height or at a slow
// landing rate, so each step down starts the time again; one that stops coming down still ends
static void failsafeKeepLandingWhileItComesDown(void)
{
    const float altitudeCm = getAltitudeCmControl();
    if (altitudeCm < failsafeState.landingLowestAltitudeCm - FAILSAFE_LANDING_PROGRESS_CM) {
        failsafeState.landingLowestAltitudeCm = altitudeCm;
        failsafeStartLandingTime();
    }
}
#endif

// A mode command from the GCS hands control back, as stick input does
void failsafeRequestRecovery(void)
{
    failsafeState.recoveryRequested = true;
}

static bool failsafeSwitchForcesStage2(void)
{
    return IS_RC_MODE_ACTIVE(BOXFAILSAFE) && failsafeConfig()->failsafe_switch_mode == FAILSAFE_SWITCH_MODE_STAGE2;
}

bool failsafeCanRecover(void)
{
    return failsafeIsReceivingRxData() && !failsafeSwitchForcesStage2();
}

bool failsafeIsReceivingRxData(void)
{
    return (failsafeState.rxLinkState == FAILSAFE_RXLINK_UP);
    // False with BOXFAILSAFE switch or when no valid packets for RXLOSS_TRIGGER_INTERVAL or any flight channel invalid for 300ms,
    // becomes true immediately BOXFAILSAFE switch reverts, or after recovery period expires when valid packets are received
    // rxLinkState RXLINK_DOWN (not up) is the trigger for the various failsafe stage 2 outcomes.
}

void failsafeOnRxSuspend(uint32_t usSuspendPeriod)
{
    failsafeState.validRxDataReceivedAt += (usSuspendPeriod / 1000);    // / 1000 to convert micros to millis
}

void failsafeOnRxResume(void)
{
    failsafeState.validRxDataReceivedAt = millis();                     // prevent RX link down trigger, restart rx link up
    failsafeState.rxLinkState = FAILSAFE_RXLINK_UP;                     // do so while rx link is up
}

void failsafeOnValidDataReceived(void)
// runs, after prior a signal loss, immediately when packets are received or the BOXFAILSAFE switch is reverted
// rxLinkState will go RXLINK_UP immediately if BOXFAILSAFE goes back ON since receivingRxDataPeriodPreset is set to zero in that case
// otherwise RXLINK_UP is delayed for the recovery period (failsafe_recovery_delay, default 500ms, 1-20, min 0.1s)
{
    failsafeState.validRxDataReceivedAt = millis();

    if (failsafeState.validRxDataFailedAt == 0) {
        // after initialisation, we sometimes only receive valid packets, so validRxDataFailedAt will remain unset (0)
        // in this setting, the time the signal is first valid is also time it was last valid, so
        // initialise validRxDataFailedAt to the time of the first valid data
        failsafeState.validRxDataFailedAt = failsafeState.validRxDataReceivedAt;
        // prevent arming until we have valid data for rxDataRecoveryPeriod after initialisation
        // show RXLOSS in OSD to indicate reason we cannot arm
        setArmingDisabled(ARMING_DISABLED_RX_FAILSAFE);
    }

    if (cmp32(failsafeState.validRxDataReceivedAt, failsafeState.validRxDataFailedAt) > (int32_t)failsafeState.receivingRxDataPeriodPreset) {
        // receivingRxDataPeriodPreset is rxDataRecoveryPeriod unless set to zero to allow immediate control recovery after switch induced failsafe
        // rxDataRecoveryPeriod defaults to 1.0s with minimum of PERIOD_RXDATA_RECOVERY (100ms)
        // link is not considered 'up', after it has been 'down', until that recovery period has expired
        failsafeState.rxLinkState = FAILSAFE_RXLINK_UP;
        // after the rxDataRecoveryPeriod, typically 1s after receiving valid data, clear RXLOSS in OSD and permit arming
        unsetArmingDisabled(ARMING_DISABLED_RX_FAILSAFE);
    }
}

void failsafeOnValidDataFailed(void)
// run from rc.c when packets are lost for more than RXLOSS_TRIGGER_INTERVAL, or immediately BOXFAILSAFE switch is active
// after the stage 1 delay has expired, sets the rxLinkState to RXLINK_DOWN, ie not up, causing failsafeIsReceivingRxData to become false
// if failsafe is configured to go direct to stage 2, this is emulated immediately in failsafeUpdateState()
{
    //  set RXLOSS in OSD and block arming after RXLOSS_TRIGGER_INTERVAL of frame loss
    setArmingDisabled(ARMING_DISABLED_RX_FAILSAFE);

    failsafeState.validRxDataFailedAt = millis();
    if ((cmp32(failsafeState.validRxDataFailedAt, failsafeState.validRxDataReceivedAt) > (int32_t)failsafeState.rxDataFailurePeriod)) {
        // sets rxLinkState = DOWN to initiate stage 2 failsafe after expiry of the Stage 1 period
        failsafeState.rxLinkState = FAILSAFE_RXLINK_DOWN;
        // show RXLOSS and block arming
    }
}

void failsafeCheckDataFailurePeriod(void)
// runs directly from scheduler, every 10ms, to validate the link
{
    if (cmp32(millis(), failsafeState.validRxDataReceivedAt) > (int32_t)failsafeState.rxDataFailurePeriod) {
        // sets link DOWN after the stage 1 failsafe period, initiating stage 2
        failsafeState.rxLinkState = FAILSAFE_RXLINK_DOWN;
        // Prevent arming with no RX link
        setArmingDisabled(ARMING_DISABLED_RX_FAILSAFE);
    }
}

LOCAL_UNUSED_FUNCTION static uint32_t failsafeFailurePeriodMs(void)
{
    return failsafeState.rxDataFailurePeriod;
}

bool failsafeGcsLossActive(void)
{
#if ENABLE_MAVLINK_GCS_FAILSAFE
    return failsafeState.gcsLoss;
#else
    return false;
#endif
}

#if ENABLE_MAVLINK_GCS_FAILSAFE
static bool failsafeGcsLost(void)
{
    const mavlinkGcsConfig_t *config = mavlinkGcsConfig();
    return config->failsafeAction != MAVLINK_GCS_FS_ACTION_OFF
        && mavlinkGcsLostFor(millis(), config->failsafeTimeoutS * MILLIS_PER_SECOND);
}
#endif

static failsafeProcedure_e failsafeActiveProcedure(void)
{
#if ENABLE_MAVLINK_GCS_FAILSAFE
    if (failsafeState.gcsLoss) {
#ifdef USE_GPS_RESCUE
        if (mavlinkGcsConfig()->failsafeAction == MAVLINK_GCS_FS_ACTION_GPS_RESCUE) {
            return FAILSAFE_PROCEDURE_GPS_RESCUE;
        }
#endif
        return FAILSAFE_PROCEDURE_AUTO_LANDING;
    }
#endif
    return failsafeConfig()->failsafe_procedure;
}

#ifdef USE_GPS_RESCUE
bool failsafeUsesGpsRescue(void)
{
#if ENABLE_MAVLINK_GCS_FAILSAFE
    if (mavlinkGcsConfig()->failsafeAction == MAVLINK_GCS_FS_ACTION_GPS_RESCUE) {
        return true;
    }
#endif
    return failsafeConfig()->failsafe_procedure == FAILSAFE_PROCEDURE_GPS_RESCUE;
}
#endif

static bool failsafeSticksActive(void)
{
#if defined(USE_RUNAWAY_TAKEOFF) || defined(USE_GPS_RESCUE) || ENABLE_MAVLINK_GCS_FAILSAFE
    return areSticksActive(failsafeConfig()->failsafe_stick_threshold);
#else
    return false;
#endif
}

static void failsafeStartProcedure(failsafeProcedure_e procedure)
{
    switch (procedure) {
        case FAILSAFE_PROCEDURE_AUTO_LANDING:
            //  Enter Stage 2 with settings for landing mode
            ENABLE_FLIGHT_MODE(FAILSAFE_MODE);
            failsafeState.phase = FAILSAFE_LANDING;
            failsafeStartLandingTime();
#if defined(USE_ALTITUDE_HOLD) && !defined(USE_WING)
            failsafeState.landingLowestAltitudeCm = getAltitudeCmControl();
#endif
            break;

        case FAILSAFE_PROCEDURE_DROP_IT:
        default:
            ENABLE_FLIGHT_MODE(FAILSAFE_MODE);
            failsafeState.phase = FAILSAFE_LANDED;
            //  go directly to FAILSAFE_LANDED
            break;
#ifdef USE_GPS_RESCUE
        case FAILSAFE_PROCEDURE_GPS_RESCUE:
#if ENABLE_RESCUE_PLAN
            if (flightPlanNavStageRescuePlan()) {
                // core.c engages the executor when it sees FAILSAFE_AUTOPILOT;
                // the deadline bounds how long we wait for that to happen.
                ENABLE_FLIGHT_MODE(FAILSAFE_MODE);
                failsafeState.phase = FAILSAFE_AUTOPILOT;
                failsafeState.autopilotEngageDeadline = millis() + FAILSAFE_AUTOPILOT_ENGAGE_GRACE_MS;
            } else {
                // no home/fix to build a rescue plan: baro-only auto-landing
                failsafeStartProcedure(FAILSAFE_PROCEDURE_AUTO_LANDING);
            }
#else
            if (gpsRescueIsConfigured()) {
                ENABLE_FLIGHT_MODE(GPS_RESCUE_MODE);
                failsafeState.phase = FAILSAFE_GPS_RESCUE;
            } else {
                // FAILSAFE_GPS_RESCUE has no landing timer: without a rescue
                // controller behind it the aircraft would fly on rxfail values
                // until the battery died. Land instead.
                failsafeStartProcedure(FAILSAFE_PROCEDURE_AUTO_LANDING);
            }
#endif
            break;
#endif
    }
}

#if ENABLE_RESCUE_PLAN && defined(USE_WING)
// A wing cannot come down where its mission ends: it stages a rescue to fly home and land there.
static bool failsafeStageRescueAtMissionEnd(void)
{
    return isFixedWing() && FLIGHT_MODE(AUTOPILOT_MODE)
        && flightPlanNavGetState() == FP_NAV_COMPLETE
        && !flightPlanNavIsRescuePlanActive()
        && flightPlanNavStageRescuePlan();
}
#endif

FAST_CODE_NOINLINE void failsafeUpdateState(void)
// triggered directly, and ONLY, by the scheduler, at 10ms = PERIOD_RXDATA_FAILURE - intervals
{
    if (!failsafeIsMonitoring()) {
        return;
    }

    bool receivingRxData = failsafeIsReceivingRxData();
    // returns state of FAILSAFE_RXLINK_UP, which
    // goes false after the stage 1 delay, whether from signal loss or BOXFAILSAFE switch activation
    // goes true immediately BOXFAILSAFE switch is reverted, or after recovery delay once signal recovers
    // essentially means 'should be in failsafe stage 2'

    DEBUG_SET(DEBUG_FAILSAFE, 2, receivingRxData);  //!< Receiving Rx Data

    bool armed = ARMING_FLAG(ARMED);
    beeperMode_e beeperMode = BEEPER_SILENCE;

    if (failsafeSwitchForcesStage2()) {
        // Force immediate stage 2 responses if mode is failsafe stage2 to emulate immediate loss of signal without waiting
        receivingRxData = false;
    }

    const bool recoveryRequested = failsafeState.recoveryRequested;
    failsafeState.recoveryRequested = false;

#if ENABLE_MAVLINK_GCS_FAILSAFE
    const bool gcsLost = failsafeGcsLost();
    if (!gcsLost) {
        failsafeState.gcsLossHandled = false;
    }
#endif

    // Beep RX lost whenever no RC data is received outside bench environment
    if (!receivingRxData && !mspSerialIsConfiguratorActive()) {
        beeperMode = BEEPER_RX_LOST;
    }

    bool reprocessState;

    do {
        reprocessState = false;

        switch (failsafeState.phase) {
            case FAILSAFE_IDLE:
                failsafeState.boxFailsafeSwitchWasOn = IS_RC_MODE_ACTIVE(BOXFAILSAFE);
                // store and use the switch state as it was at the start of the failsafe
                if (armed) {
#if ENABLE_FLIGHT_PLAN
                    bool autopilotControlsThrottle = FLIGHT_MODE(AUTOPILOT_MODE) && flightPlanNavIsActive();
#else
                    bool autopilotControlsThrottle = false;
#endif
#ifdef USE_WING
                    // a wing in altitude hold flies its own throttle, wherever the stick sits
                    autopilotControlsThrottle = autopilotControlsThrottle
                        || (isFixedWing() && FLIGHT_MODE(ALT_HOLD_MODE) && autopilotThrottleValid());
#endif
                    // Track throttle command below minimum time
                    if (calculateThrottleStatus() != THROTTLE_LOW) {
                        failsafeState.throttleLowPeriod = millis() + failsafeConfig()->failsafe_throttle_low_delay * MILLIS_PER_TENTH_SECOND;
                    }
                    if (failsafeState.boxFailsafeSwitchWasOn && (failsafeConfig()->failsafe_switch_mode == FAILSAFE_SWITCH_MODE_KILL)) {
                        // Failsafe switch is configured as KILL switch and is switched ON
                        failsafeState.active = true;
                        failsafeState.events++;
                        ENABLE_FLIGHT_MODE(FAILSAFE_MODE);
                        failsafeState.phase = FAILSAFE_LANDED;
                        //  go to landed immediately
                        failsafeState.receivingRxDataPeriodPreset = failsafeState.rxDataRecoveryPeriod;
                        //  allow re-arming 1 second after Rx recovery, customisable
                        reprocessState = true;
                    } else if (!receivingRxData) {
                        if ((millis() > failsafeState.throttleLowPeriod && !autopilotControlsThrottle
#ifdef USE_GPS_RESCUE
                            && failsafeConfig()->failsafe_procedure != FAILSAFE_PROCEDURE_GPS_RESCUE
#endif
                            )
                            // a wing still in the hand is on the ground, whatever the throttle
                            || launchWingAwaitingThrow()) {
                            //  JustDisarm if throttle was LOW for at least 'failsafe_throttle_low_delay' before failsafe
                            //  protects against false arming when the Tx is powered up after the quad
                            failsafeState.active = true;
                            failsafeState.events++;
                            ENABLE_FLIGHT_MODE(FAILSAFE_MODE);
                            failsafeState.phase = FAILSAFE_LANDED;
                            //  go directly to FAILSAFE_LANDED
                            failsafeState.receivingRxDataPeriodPreset = failsafeState.rxDataRecoveryPeriod;
                            //  allow re-arming 1 second after Rx recovery, customisable
                        } else {
                            failsafeState.phase = FAILSAFE_RX_LOSS_DETECTED;
                        }
                        reprocessState = true;
#if ENABLE_MAVLINK_GCS_FAILSAFE
                    } else if (gcsLost && !failsafeState.gcsLossHandled) {
                        // the RC link is up, so the pilot can still take over with the sticks
                        failsafeState.gcsLossHandled = true;
                        failsafeState.gcsLoss = true;
                        failsafeState.phase = FAILSAFE_RX_LOSS_DETECTED;
                        reprocessState = true;
#endif
                    }
                } else {
                    // When NOT armed, enable failsafe mode to show warnings in OSD
                    if (failsafeState.boxFailsafeSwitchWasOn) {
                        ENABLE_FLIGHT_MODE(FAILSAFE_MODE);
                    } else {
                        DISABLE_FLIGHT_MODE(FAILSAFE_MODE);
                    }
                    // Throttle low period expired (= low long enough for JustDisarm)
                    failsafeState.throttleLowPeriod = 0;
                }
                break;

            case FAILSAFE_RX_LOSS_DETECTED:
                if (receivingRxData && !failsafeGcsLossActive()) {
                    failsafeState.phase = FAILSAFE_RX_LOSS_RECOVERED;
                } else {
                    failsafeState.active = true;
                    failsafeState.events++;
#if ENABLE_FLIGHT_PLAN
                    if (FLIGHT_MODE(AUTOPILOT_MODE) && flightPlanNavIsActive()
                        && flightPlanNavGetState() != FP_NAV_COMPLETE
                        && flightPlanNavGetState() != FP_NAV_ABORTED
                        && autopilotConfig()->rxLossPolicy == AP_RX_LOSS_CONTINUE) {
                        // keep flying the mission; FAILSAFE_AUTOPILOT monitors it
                        // and falls back to the configured procedure when it ends
                        ENABLE_FLIGHT_MODE(FAILSAFE_MODE);
                        failsafeState.phase = FAILSAFE_AUTOPILOT;
#if ENABLE_RESCUE_PLAN
                        // mission already engaged: no engage grace applies
                        failsafeState.autopilotEngageDeadline = millis();
#endif
                    } else if (FLIGHT_MODE(AUTOPILOT_MODE)
                        && autopilotConfig()->rxLossPolicy == AP_RX_LOSS_LAND) {
                        // land at the current position: the mission disengages, and
                        // pos-hold anchors the failsafe auto-landing descent
                        failsafeStartProcedure(FAILSAFE_PROCEDURE_AUTO_LANDING);
                    } else
#endif
                    {
                        failsafeStartProcedure(failsafeActiveProcedure());
                    }
                    if (failsafeState.boxFailsafeSwitchWasOn) {
                        failsafeState.receivingRxDataPeriodPreset = 0;
                        // recover immediately if failsafe was triggered by a switch
                    } else {
                        failsafeState.receivingRxDataPeriodPreset = failsafeState.rxDataRecoveryPeriod;
                        // recover from true link loss failsafe 1 second after RC Link recovers
                    }
                }
                reprocessState = true;
                break;

            case FAILSAFE_LANDING:
                if (receivingRxData && (!failsafeGcsLossActive() || failsafeSticksActive() || recoveryRequested)) {
                    failsafeState.phase = FAILSAFE_RX_LOSS_RECOVERED;
                    reprocessState = true;
                } else {
                    if (armed) {
                        beeperMode = BEEPER_RX_LOST_LANDING;
                    }
#if defined(USE_WING) && defined(USE_ALTITUDE_HOLD)
                    if (isAltHoldActive() && !altHoldGroundContact()) {
                        // coming down under altitude hold, a wing could be anywhere above the ground
                        // when the time is up: its time only runs on the ground
                        failsafeStartLandingTime();
                    }
#endif
#if defined(USE_ALTITUDE_HOLD) && !defined(USE_WING)
                    if (isAltHoldActive()) {
                        failsafeKeepLandingWhileItComesDown();
                    }
#endif
                    if (failsafeShouldHaveCausedLandingByNow() || crashRecoveryModeActive() || !armed) {
                        // to manually disarm while Landing, aux channels must be enabled
                        // note also that disarming via arm box must be possible during failsafe in rc_controls.c
                        // this should be blocked during signal not received periods, to avoid false disarms
                        // but should be allowed otherwise, eg after signal recovers, or during switch initiated failsafe
                        failsafeState.phase = FAILSAFE_LANDED;
                        reprocessState = true;
                    }
                }
                break;
#ifdef USE_GPS_RESCUE
            case FAILSAFE_GPS_RESCUE:
                if (receivingRxData) {
                    if (areSticksActive(failsafeConfig()->failsafe_stick_threshold) || failsafeState.boxFailsafeSwitchWasOn || recoveryRequested) {
                        // exits the rescue immediately if failsafe was initiated by switch, otherwise
                        // requires stick input to exit the rescue after a true Rx loss failsafe
                        // NB this test requires stick inputs to be received during GPS Rescue see PR #7936 for rationale
                        failsafeState.phase = FAILSAFE_RX_LOSS_RECOVERED;
                        reprocessState = true;
                    }
                } else {
                    if (armed) {
                        beeperMode = BEEPER_RX_LOST_LANDING;
                    } else {
                        // to manually disarm while in GPS Rescue, aux channels must be enabled
                        failsafeState.phase = FAILSAFE_LANDED;
                        reprocessState = true;
                    }
                }
                break;
#endif
#if ENABLE_FLIGHT_PLAN
            case FAILSAFE_AUTOPILOT:
                if (receivingRxData && (areSticksActive(failsafeConfig()->failsafe_stick_threshold) || failsafeState.boxFailsafeSwitchWasOn || recoveryRequested)) {
                    // same recovery rules as GPS Rescue: a true link-loss failsafe
                    // needs stick input to hand control back
                    failsafeState.phase = FAILSAFE_RX_LOSS_RECOVERED;
                    reprocessState = true;
                } else if (receivingRxData && !failsafeGcsLossActive()) {
                    // the RC link is back: hold the mission until the pilot takes over
                } else if (!armed) {
                    failsafeState.phase = FAILSAFE_LANDED;
                    reprocessState = true;
#if ENABLE_RESCUE_PLAN
                } else if (!FLIGHT_MODE(AUTOPILOT_MODE)
                    && flightPlanNavGetState() != FP_NAV_COMPLETE
                    && flightPlanNavGetState() != FP_NAV_ABORTED
                    && cmp32(millis(), failsafeState.autopilotEngageDeadline) < 0) {
                    // a staged rescue mission is waiting for core.c to engage
                    // the executor; give it the grace window before degrading
                    beeperMode = BEEPER_RX_LOST_LANDING;
#ifdef USE_WING
                } else if (failsafeStageRescueAtMissionEnd()) {
                    beeperMode = BEEPER_RX_LOST_LANDING;
#endif
                } else if (!FLIGHT_MODE(AUTOPILOT_MODE)
                    || flightPlanNavGetState() == FP_NAV_COMPLETE
                    || flightPlanNavGetState() == FP_NAV_ABORTED) {
                    // mission ended, aborted, never engaged, or lost its
                    // requirements while the link is still down. Re-selecting
                    // GPS-RESCUE would re-stage the mission that just failed,
                    // so degrade to the baro-only auto-landing instead.
                    failsafeProcedure_e fallback = failsafeActiveProcedure();
                    if (fallback == FAILSAFE_PROCEDURE_GPS_RESCUE) {
                        fallback = FAILSAFE_PROCEDURE_AUTO_LANDING;
                    }
                    failsafeStartProcedure(fallback);
                    reprocessState = true;
#else
                } else if (!FLIGHT_MODE(AUTOPILOT_MODE)
                    || flightPlanNavGetState() == FP_NAV_COMPLETE
                    || flightPlanNavGetState() == FP_NAV_ABORTED) {
                    // mission ended, aborted, or lost its requirements (e.g. GPS)
                    // while the link is still down: fall back to the configured procedure
                    failsafeStartProcedure(failsafeActiveProcedure());
                    reprocessState = true;
#endif
                } else {
                    beeperMode = BEEPER_RX_LOST_LANDING;
                }
                break;
#endif
            case FAILSAFE_LANDED:
                disarm(DISARM_REASON_FAILSAFE);
                setArmingDisabled(ARMING_DISABLED_FAILSAFE);
                //  prevent accidently rearming by an intermittent rx link
                failsafeState.receivingRxDataPeriod = millis() + failsafeState.receivingRxDataPeriodPreset;
                //  customise receivingRxDataPeriod according to type of failsafe
                failsafeState.phase = FAILSAFE_RX_LOSS_MONITORING;
                reprocessState = true;
                break;

            case FAILSAFE_RX_LOSS_MONITORING:
                // receivingRxData is true when we get valid Rx Data and the recovery period has expired
                // for switch initiated failsafes, the recovery period is zero
                if (receivingRxData) {
                    if (millis() > failsafeState.receivingRxDataPeriod) {
                        // rx link is good now
                        failsafeState.phase = FAILSAFE_RX_LOSS_RECOVERED;
                        reprocessState = true;
                    }
                } else {
                    failsafeState.receivingRxDataPeriod = millis() + failsafeState.receivingRxDataPeriodPreset;
                }
                break;

            case FAILSAFE_RX_LOSS_RECOVERED:
                // Entering IDLE, terminating failsafe, reset throttle low timer
                failsafeState.throttleLowPeriod = millis() + failsafeConfig()->failsafe_throttle_low_delay * MILLIS_PER_TENTH_SECOND;
                failsafeState.phase = FAILSAFE_IDLE;
                failsafeState.active = false;
#if ENABLE_MAVLINK_GCS_FAILSAFE
                failsafeState.gcsLoss = false;
#endif
#ifdef USE_GPS_RESCUE
                DISABLE_FLIGHT_MODE(GPS_RESCUE_MODE);
#endif
                DISABLE_FLIGHT_MODE(FAILSAFE_MODE);
                unsetArmingDisabled(ARMING_DISABLED_FAILSAFE);
                reprocessState = true;
                break;

            default:
                break;
        }

        DEBUG_SET(DEBUG_FAILSAFE, 0, failsafeState.boxFailsafeSwitchWasOn);  //!< Failsafe Switch Was On
        DEBUG_SET(DEBUG_FAILSAFE, 3, failsafeState.phase);                   //!< Failsafe Phase [enum:failsafePhase_e]

    } while (reprocessState);

    if (beeperMode != BEEPER_SILENCE) {
        beeper(beeperMode);
    }
}
