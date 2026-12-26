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

#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

#if ENABLE_VIRTUAL_PITOT

#include "common/utils.h"

#include "drivers/pitot/pitot_virtual.h"

// written by the SITL FDM thread, read by the pitot task
static float virtualDiffPressurePa;
static float virtualTemperatureK = VIRTUAL_PITOT_TEMPERATURE_K;

void virtualPitotSet(float diffPressurePa, float temperatureK)
{
    __atomic_store(&virtualDiffPressurePa, &diffPressurePa, __ATOMIC_RELAXED);
    __atomic_store(&virtualTemperatureK, &temperatureK, __ATOMIC_RELAXED);
}

static bool virtualPitotRead(pitotDev_t *pitot, float *diffPressurePa, float *temperatureK)
{
    UNUSED(pitot);

    __atomic_load(&virtualDiffPressurePa, diffPressurePa, __ATOMIC_RELAXED);
    __atomic_load(&virtualTemperatureK, temperatureK, __ATOMIC_RELAXED);
    return true;
}

bool virtualPitotDetect(pitotDev_t *pitot)
{
    pitot->read = virtualPitotRead;
    return true;
}
#endif // ENABLE_VIRTUAL_PITOT
