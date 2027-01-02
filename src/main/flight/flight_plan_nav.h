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

#include <stdbool.h>
#include <stdint.h>

#include "common/time.h"

#include "pg/flight_plan.h"

typedef enum {
    FP_NAV_IDLE = 0,
    FP_NAV_TARGETING,
    FP_NAV_HOLDING,
    FP_NAV_COMPLETE,
    FP_NAV_LANDING,
    FP_NAV_ABORTED,
} flightPlanNavState_e;

typedef enum {
    FP_ABORT_NONE = 0,
    FP_ABORT_ESTIMATOR,     // XY position estimate became invalid mid-mission
    FP_ABORT_STALLED,       // no progress toward the target within the stall window
    FP_ABORT_FLYAWAY,       // distance to target grew past the flyaway margin
    FP_ABORT_HEADING,       // no heading to fly on: rescue heading recovery timed out, or an RTL item found none
    FP_ABORT_MAG_FAULT,     // course-over-ground disagreed with heading at speed: parked wings-level
} flightPlanAbortReason_e;

void flightPlanNavInit(void);

// Called when AUTOPILOT mode transitions to active. Flies a staged rescue, else a
// staged guided plan, else the stored mission from where it was left. If the
// estimator has no GPS origin yet, the executor stays IDLE and
// flightPlanNavUpdate() retries dispatch.
void flightPlanNavEngage(void);

// Called when AUTOPILOT mode transitions to inactive; clears any pending target.
void flightPlanNavDisengage(void);

// Called periodically while AUTOPILOT is active; the caller determines the
// cadence (currently processRxModes()). currentTimeUs must be the current
// monotonic microsecond timestamp. Drives HOLD-state timeout and retries
// waypoint dispatch when a GPS origin becomes available.
void flightPlanNavUpdate(timeUs_t currentTimeUs);

bool flightPlanNavIsActive(void);
flightPlanNavState_e flightPlanNavGetState(void);
#if ENABLE_FLIGHT_PLAN
bool flightPlanNavIsLanding(void);
float flightPlanNavGetLandingRateCmS(void);
#else
static inline bool flightPlanNavIsLanding(void) { return false; }
static inline float flightPlanNavGetLandingRateCmS(void) { return 0.0f; }
#endif
uint8_t flightPlanNavGetCurrentIndex(void);
flightPlanAbortReason_e flightPlanNavGetAbortReason(void);

// Live navigation geometry to the active waypoint, for OSD/CLI readouts. All
// three return a sentinel when the executor is not tracking a target:
// distance < 0, bearing < 0, ETA == 0. ETA also returns 0 when horizontal
// speed is below 0.5 m/s (no meaningful estimate), so callers must treat 0 as
// "no ETA" rather than "arrived".
float flightPlanNavGetDistanceToWaypointM(void);
int32_t flightPlanNavGetBearingToWaypointDeciDeg(void);
uint16_t flightPlanNavGetEtaSeconds(void);

// Set the active waypoint (MAVLink DO_SET_MISSION_CURRENT and MISSION_SET_CURRENT).
// While the executor is running the PG mission it re-dispatches to that leg; otherwise it becomes
// the index the mission resumes from. Returns false (and does nothing) for
// out-of-range indices and while a rescue or geofence plan is active.
bool flightPlanNavSetCurrentIndex(uint8_t index);

// Orbit period (deciseconds) for a leg flown at speedCmS (0 = autopilot max
// velocity), at the configured pattern radius. A guided orbit uses the speed
// override and radiusM (0 = configured radius) when set. Converts MAVLink turn
// counts to and from hold durations.
uint16_t flightPlanNavOrbitPeriodDs(uint16_t speedCmS);
uint16_t flightPlanNavGuidedOrbitPeriodDs(uint16_t speedCmS, float radiusM);

// Replace the active mission with a small synthesised runtime plan (at most 4
// waypoints, copied). Only valid while the executor is active. The injected
// plan does not survive a switch cycle; the mission resumes where it was left.
bool flightPlanNavInjectPlan(const waypoint_t *waypoints, uint8_t count);
bool flightPlanNavIsInjectedPlanActive(void);

// Guided plan (at most 4 waypoints, copied): flown at once while the executor
// is active, else staged for the next engage. It lasts until replaced or the
// executor disengages. A non-zero orbitRadiusM sets the HOLD orbit radius, as in
// MAVLink: positive orbits clockwise, negative counter-clockwise. It drops a
// staged or flying rescue. LeaveGuided cancels a staged guided plan and hands an
// active one back to the stored mission where it was left.
bool flightPlanNavSetGuidedPlan(const waypoint_t *waypoints, uint8_t count, float orbitRadiusM);
// False while a rescue has no heading yet, as position control cannot fly another plan, or while
// the rescue switch holds the altitude-only descent.
bool flightPlanNavMayReplacePlan(void);
void flightPlanNavCancelGuided(void);
void flightPlanNavLeaveGuided(void);
bool flightPlanNavIsGuided(void);
bool flightPlanNavIsGuidedLanding(void);
#if ENABLE_FLIGHT_PLAN
bool flightPlanNavIsTakingOff(void);
#else
static inline bool flightPlanNavIsTakingOff(void) { return false; }
#endif

// The stored mission resumes where it was left, across guided plans, rescues
// and disengage. StartMission restarts it at index; ResumeMission continues a
// mission that a guided plan took over. Both re-dispatch while active.
// StartMission drops a staged or flying rescue.
bool flightPlanNavStartMission(uint8_t index);
// Starts the stored mission as StartMission does, at the waypoint it was left at or aborted on and
// with the modifiers of that leg. A completed mission starts at its first waypoint.
bool flightPlanNavContinueMission(void);
// True when the first positional waypoint of the stored mission at or after index is TAKEOFF.
// altCm gets the altitude it climbs to, after any ALT_CHANGE before it.
bool flightPlanNavMissionTakeoffAltitude(uint8_t index, int32_t *altCm);
bool flightPlanNavResumeMission(void);
uint8_t flightPlanNavGetMissionIndex(void);
// Differs after the stored mission, or the waypoint it resumes at, changed.
uint8_t flightPlanNavGetMissionRevision(void);
bool flightPlanNavIsMissionPaused(void);
bool flightPlanNavIsMissionReturning(void);
// True while the stored mission is flown or a mission start waits to engage.
bool flightPlanNavIsFlyingMission(void);
// True while the executor holds where it finished the stored mission, until that mission changes.
bool flightPlanNavIsMissionComplete(void);

// Cruise speed for every non-rescue leg (0 = each leg's own speed), capped to
// the autopilot max velocity. Applies to the leg being flown.
void flightPlanNavSetSpeedOverride(uint16_t speedCmS);

// Disarm: the next flight starts the mission at its first waypoint at its own speeds.
void flightPlanNavResetFlight(void);

// A new mission starts at its first waypoint, and a guided plan can no longer resume the old one.
void flightPlanNavMissionChanged(void);

#if ENABLE_RESCUE_PLAN
// Synthesise a failsafe rescue mission (brake and climb, fly home, land; or
// brake and land where the craft stops, when that is near home) from the
// current position and home, staged for the next flightPlanNavEngage() to
// consume in place of the PG mission; injected immediately if the executor is
// already active. Returns false when no home or fix exists to build a plan, or
// a craft stopping near home has no heading to hold its position with — the
// caller then degrades to an altitude-only landing.
bool flightPlanNavStageRescuePlan(void);
// Call every RX cycle, even with the switch off. Returns true when the autopilot has a plan to fly.
// Without a usable plan, descend on altitude alone. A multirotor Rescue retries after XY loss.
// Other aborts latch descent until release, which cancels a pending Rescue unless failsafe owns it.
// Failsafe handles its own fallback. Once the link returns it can resume the mission it was continuing.
bool flightPlanNavUpdateRescueSwitch(bool requested, bool failsafeAutopilot, timeUs_t currentTimeUs);
bool flightPlanNavIsRescuePlanActive(void);

// Altitude-only emergency descent for a switch-invoked rescue that cannot stage
// (no home/fix) or whose plan aborts (flyaway/stall/GPS loss/heading). alt-hold
// drives a baro-only descent - valid with the XY position estimate invalid -
// while this detects touchdown and disarms (DISARM_REASON_LANDING), matching the
// legacy emergency-descent behaviour. Called by flightPlanNavUpdateRescueSwitch();
// the query drives the alt-hold descent branch and the OSD annunciation.
void flightPlanNavRescueDescent(bool request, timeUs_t currentTimeUs);
bool flightPlanNavIsRescueDescentActive(void);
#else
static inline bool flightPlanNavIsRescuePlanActive(void) { return false; }
static inline bool flightPlanNavIsRescueDescentActive(void) { return false; }
#endif

// Single observer slot for "waypoint reached" — invoked with the index of the
// waypoint that was just reached, before any HOLD timer or advance. Pass NULL
// to detach. Used by telemetry/mavlink_mission to emit MISSION_ITEM_REACHED.
typedef void (*flightPlanWaypointReachedFn)(uint8_t index);
void flightPlanNavSetReachedListener(flightPlanWaypointReachedFn fn);
