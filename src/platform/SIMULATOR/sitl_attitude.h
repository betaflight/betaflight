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
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

// Convert the attitude quaternion the legacy bridges (X-Plane, RealFlight) send
// into Betaflight's body-to-world quaternion (NWU body, NWU world), as (w, x, y, z).
//
// The bridges send the FRD-body to NED-world attitude. Each frame is its NWU
// frame turned by Rx(pi). Conjugating by Rx(pi) negates the y and z parts.
static inline void sitlLegacyAttitudeQuat(const double qSim[4], float att[4])
{
    att[0] = qSim[0];
    att[1] = qSim[1];
    att[2] = -qSim[2];
    att[3] = -qSim[3];
}

// Convert the attitude quaternion the Gazebo BetaflightPlugin sends into
// Betaflight's body-to-world quaternion (NWU body, NWU world), as (w, x, y, z).
//
// The plugin sends M conjugated by Rx(pi): q_plugin = Rx(pi) * M * Rx(pi), with
// M the FLU-body to ENU-world attitude. Conjugating by Rx(pi) negates the y and
// z parts, so negating them again gives M back.
//
// The FLU body frame is Betaflight's NWU body frame. The world frame must turn
// from ENU to NWU: North = +y_ENU and West = -x_ENU, so (e, n, u) -> (n, -e, u).
// That is a rotation of -pi/2 about Z, and q = Rz(-pi/2) * M.
//
// Rz(+pi/2) instead puts the heading 180 deg off: the quaternion yaw (CCW) reads
// +90 for a craft that faces East, where it must read -90. Position hold then steers the wrong way, and the
// craft tilts away as soon as it leaves the ground.
static inline void sitlGazeboAttitudeQuat(const double qPlugin[4], float att[4])
{
    const float mW = qPlugin[0];
    const float mX = qPlugin[1];
    const float mY = -qPlugin[2];
    const float mZ = -qPlugin[3];
    static const float k = 0.70710678f; // cos(pi/4) = sin(pi/4)

    // Rz(-pi/2) = (k, 0, 0, -k), multiplied on the left of M
    att[0] = k * (mW + mZ);
    att[1] = k * (mX + mY);
    att[2] = k * (mY - mX);
    att[3] = k * (mZ - mW);
}
