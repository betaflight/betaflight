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

#include "common/maths.h"
#include "drivers/dshot.h"
#include "drivers/dshot_command.h"

// DShot encodes the electrical period in microseconds with a 3-bit exponent and a 9-bit mantissa.
static inline uint16_t sitlDshotPeriod(float periodUs)
{
    if (!floatIsFinite(periodUs) || periodUs < 0.0f) {
        return 0;
    }
    if (periodUs == 0.0f || periodUs >= (511 << 7)) {
        return 0xfff; // Stopped
    }
    if (periodUs < 10.0f) {
        return 0; // The decoded eRPM in units of 100 must fit in uint16_t.
    }

    unsigned mantissa = (unsigned)(periodUs + 0.5f);
    unsigned exponent = 0;
    while (mantissa > 511) {
        mantissa >>= 1;
        exponent++;
    }
    return (exponent << 9) | mantissa;
}

#define SITL_DSHOT_MOTORS 8

typedef struct {
    uint16_t period[SITL_DSHOT_MOTORS];
    bool pending;
    uint8_t motorCount;
    bool reset;
} sitlDshotSample_t;

static inline void sitlDshotReceive(sitlDshotSample_t *sample, const float *periodUs, int bytes, bool reconnect)
{
    sample->pending = true;
    // Only complete four- or eight-motor extensions carry telemetry.
    const bool complete = bytes == 4 * sizeof(float) || bytes == SITL_DSHOT_MOTORS * sizeof(float);
    sample->motorCount = complete ? bytes / sizeof(float) : 0;
    // A newer packet can arrive before the motor task sees the disconnect.
    sample->reset |= reconnect || !sample->motorCount;
    for (unsigned i = 0; i < sample->motorCount; i++) {
        sample->period[i] = sitlDshotPeriod(periodUs[i]);
    }
}

// Motor speed for a DShot value, negative when the motor turns in reverse
static inline float sitlDshotMotorSpeed(uint16_t value, bool is3D, bool *reversed)
{
    if (value == DSHOT_CMD_SPIN_DIRECTION_NORMAL) {
        *reversed = false;
    } else if (value == DSHOT_CMD_SPIN_DIRECTION_REVERSED) {
        *reversed = true;
    }

    if (value < DSHOT_MIN_THROTTLE) {
        return 0.0f;
    }

    float speed;
    if (!is3D) {
        speed = (float)(value - DSHOT_MIN_THROTTLE) / DSHOT_RANGE;
    } else if (value < DSHOT_3D_FORWARD_MIN_THROTTLE) {
        speed = -(float)(value - DSHOT_MIN_THROTTLE) / (DSHOT_3D_FORWARD_MIN_THROTTLE - 1 - DSHOT_MIN_THROTTLE);
    } else {
        speed = (float)(value - DSHOT_3D_FORWARD_MIN_THROTTLE) / (DSHOT_MAX_THROTTLE - DSHOT_3D_FORWARD_MIN_THROTTLE);
    }

    return *reversed ? -speed : speed;
}
