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

#include <stdint.h>

#include "pg/pg.h"

#define AUTOPILOT_MAX_ANGLE_MIN 10
#define AUTOPILOT_MAX_ANGLE_MAX 70
#define AUTOPILOT_THROTTLE_MIN_MIN 1050
#define AUTOPILOT_THROTTLE_MIN_MAX 1400
#define AUTOPILOT_THROTTLE_MAX_MIN 1400
#define AUTOPILOT_THROTTLE_MAX_MAX 2000
// ap_hover_throttle is 0, or a fixed hover throttle from AUTOPILOT_HOVER_THROTTLE_FIXED_MIN to
// AUTOPILOT_HOVER_THROTTLE_MAX.
// 0 = no fixed hover throttle: the throttle captured on altitude hold entry is used while
// altitude hold is active, AP_HOVER_THROTTLE_DEFAULT otherwise.
// The CLI and MSP ranges start at 0, so they also accept the values in between. Those are not
// a hover throttle: autopilotFixedHoverThrottle() reads them as 0, and validateAndFixConfig()
// stores them as 0.
#define AUTOPILOT_HOVER_THROTTLE_MIN 0
#define AUTOPILOT_HOVER_THROTTLE_FIXED_MIN 1100
#define AUTOPILOT_HOVER_THROTTLE_MAX 1700

// Default ap_hover_throttle. A target whose airframe hovers elsewhere, such as SITL
// with its simulated model, can define its own.
#ifndef AP_HOVER_THROTTLE_DEFAULT
#define AP_HOVER_THROTTLE_DEFAULT 1275U
#endif
#define AUTOPILOT_PID_GAIN_MAX 200

// Yaw control modes
typedef enum {
    YAW_MODE_VELOCITY = 0,  // Multirotor: point nose in velocity direction
    YAW_MODE_BEARING = 1,   // Multirotor: point nose at waypoint
    YAW_MODE_HYBRID = 2,    // Multirotor: blend based on distance
    YAW_MODE_FIXED = 3,     // Multirotor: no yaw control
    YAW_MODE_DAMPENER = 4,  // Wing: yaw rate damper (coordinated turns)
    YAW_MODE_COUNT
} autopilotYawMode_e;

// RX Loss Policy: What to do when RC signal is lost during autopilot
typedef enum {
    AP_RX_LOSS_DISABLE = 0,     // Disable autopilot, use standard failsafe
    AP_RX_LOSS_CONTINUE = 1,    // Continue mission (if GPS valid)
    AP_RX_LOSS_LAND = 2,        // Land at current position
    AP_RX_LOSS_COUNT
} autopilotRxLossPolicy_e;

// Geofence action: What to do when craft exceeds max distance from home
typedef enum {
    AP_GEOFENCE_LAND = 0,       // Land at current position (safest default)
    AP_GEOFENCE_RTH = 1,        // Return to home then land
    AP_GEOFENCE_COUNT
} autopilotGeofenceAction_e;

typedef struct autopilotConfig_s {
    uint8_t landingAltitudeM;   // altitude below which landing behaviours can change, metres
    uint16_t hoverThrottle;      // value used at the start of a rescue or position hold, 0 = none fixed: read it with autopilotFixedHoverThrottle()
    uint16_t throttleMin;
    uint16_t throttleMax;
    uint8_t altitudeP;
    uint8_t altitudeI;
    uint8_t altitudeD;
    uint8_t altitudeA;
    uint8_t altitudeF;
    uint8_t positionP;
    uint8_t positionI;
    uint8_t positionD;
    uint8_t positionA;
    uint8_t positionF;
    uint8_t positionCutoff;
    uint8_t stopThreshold;       // percent of the speed carried into braking, floored at 1 cm/s: braking captures the position hold target once the speed falls below it
    uint8_t maxAngle;

    // Drag feedforward and velocity setpoint cap (maxVelocity also sets the full-stick velocity target in position hold)
    uint8_t velocityDragCoeff;        // linear drag feedforward, 0-100: degrees = coeff * 0.0002 * velocity cm/s (default 50 = 5 deg at 5 m/s)
    uint16_t maxVelocity;             // cm/s, maximum velocity setpoint (default 500 = 5 m/s)

    // Waypoint navigation parameters
    uint16_t waypointArrivalRadius;   // cm, arrival detection radius (default 500)
    uint16_t waypointHoldRadius;      // cm, hold pattern radius (default 200)
    uint16_t stickDeadband;           // RC units (0-500), deadband for pilot override (default 50)
    uint16_t throttleDeadband;        // RC units (0-500), throttle override deadband (default 50)

    // Leg-line carrot path tracking and turn-angle cornering (en-route FLYOVER/FLYBY legs)
    uint16_t navCornerSpeed;          // cm/s, minimum speed carried across a waypoint gate (default 220)
    uint16_t navCornerDeltaV;         // cm/s, constant velocity-change budget per corner (default 440)
    uint16_t navDecel;                // cm/s^2, approach deceleration for the corner speed profile (default 250)
    uint16_t navAccel;                // cm/s^2, how fast a leg's commanded velocity may change: the carrot's, and a point leg's ramp (default 250)
    uint8_t  navCarrotLeadTime;       // deciseconds of travel ahead of it the carrot steers onto the leg line toward (default 12 = 1.2s)
    uint16_t navCarrotLeadMax;        // cm, the most that look-ahead may be (default 2500)
    uint16_t navPreturnDist;          // cm, approach zone over which the nose blends onto the next leg (default 1500)

    // Yaw control parameters
    uint8_t yawMode;                  // autopilotYawMode_e (default YAW_MODE_VELOCITY)
    uint8_t yawP;                     //heading error P gain, scaled by AP_YAW_P_SCALE
    uint8_t maxYawRate;               // deg/s, maximum yaw rate

    uint16_t minForwardVelocity;      // cm/s, minimum forward velocity: GPS course reliability (multirotor) / stall prevention (wing)

    // Velocity buildup (acceleration from stationary)
    uint8_t velocityBuildupMaxPitch;  // degrees, clamp on the velocity-loop P vector, so the pitch bias while accelerating; drag FF/I/D ride on top, maxAngle bounds the total (default 8)

    // Turn rate and holding patterns
    uint8_t maxTurnRate;              // deg/s, maximum turn rate (default 3 for rate-1 turn, configurable 1-90)
    uint16_t holdOrbitRadius;         // cm, radius for orbit holding pattern (default 1000 = 10m)
    uint16_t holdFigure8Width;        // cm, width of figure-8 pattern (default 2000 = 20m)

    // Landing sequence
    uint8_t landingDescentRate;       // cm/s, descent rate during landing (default 50 = 0.5 m/s)
    uint8_t landingDetectionTime;     // deciseconds, time below threshold for touchdown detection (default 10 = 1s)
    uint8_t landingSpiralEnable;      // 0=straight descent, 1=spiral (avoid vortex ring state, default 1)
    uint16_t landingSpiralRadius;     // cm, radius of spiral pattern (default 200 = 2m)
    uint8_t landingSpiralRate;        // deg/s, rotation rate (default 10 = 10 deg/s)
    uint8_t landingVelocityThreshold; // cm/s, max velocity for touchdown (default 50 = 0.5 m/s)
    uint16_t landingThrottleThreshold; // RC units, max throttle deviation for touchdown (default 100)

    // L1 Nonlinear Guidance parameters
    uint8_t  l1Enable;                // 0=direct targeting, 1=L1 guidance (default 1)
    uint16_t l1Period;                // L1 damping period, deciseconds (default 20 = 2.0s)
    uint16_t l1MinLookahead;          // Minimum lookahead distance, cm (default 1000 = 10m)
    uint16_t l1MaxLookahead;          // Maximum lookahead distance, cm (default 10000 = 100m)
    uint16_t l1MaxCrossTrackError;    // Max cross-track error before fallback, cm (default 10000 = 100m)
    uint8_t l1TurnRate;              // deg/s, max turn rate for arc transitions between waypoints (default 8, 0=disabled)

    // Vertical track: climb to min altitude, then follow glide slope to waypoint
    uint8_t minNavAltitudeM;          // metres AGL, minimum altitude before horizontal navigation (default 5)

    // Safety: RX loss policy
    uint8_t rxLossPolicy;             // autopilotRxLossPolicy_e (default AP_RX_LOSS_DISABLE)

    // Safety: Geofence (max distance from home)
    uint16_t maxDistanceFromHomeM;    // meters, 0 = disabled (default 0)
    uint8_t geofenceAction;           // autopilotGeofenceAction_e (default AP_GEOFENCE_LAND)
} autopilotConfig_t;

PG_DECLARE(autopilotConfig_t, autopilotConfig);

// the fixed hover throttle a hoverThrottle value stands for, 0 if none
static inline uint16_t autopilotFixedHoverThrottle(uint16_t hoverThrottle)
{
    return hoverThrottle < AUTOPILOT_HOVER_THROTTLE_FIXED_MIN ? 0 : hoverThrottle;
}
