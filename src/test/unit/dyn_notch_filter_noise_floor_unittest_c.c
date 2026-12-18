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

// Compiles dyn_notch_filter.c as C (it uses C complex numbers) and exposes the noise threshold of
// STEP_CALC_FREQUENCIES for an exact spectrum to the C++ unit test. It also gives the test the
// non-empty _SRC the framework requires.

#include <stdint.h>
#include <string.h>

#include "build/debug.h"
#include "sensors/gyro.h"

uint8_t debugMode = 0;
int16_t debug[DEBUG16_VALUE_COUNT];
gyro_t gyro = {};

uint32_t micros(void) { return 0; }
uint8_t calculateThrottlePercentAbs(void) { return 0; }

#include "flight/dyn_notch_filter.c"

int dynNotchTestBinCount(void)
{
    return SDFT_BIN_COUNT;
}

// Run STEP_CALC_FREQUENCIES on `spectrum` (SDFT_BIN_COUNT bins) with the given peaks (ascending
// bin order, as STEP_DETECT_PEAKS leaves them) and return the noise threshold it used.
float dynNotchTestNoiseThreshold(const float *spectrum, const int *peakBins, const float *peakValues,
                                 int peakCount, int floorStartBin, int endBin)
{
    memset(&state, 0, sizeof(state));
    memset(peaks, 0, sizeof(peaks));
    memcpy(sdftData, spectrum, SDFT_BIN_COUNT * sizeof(float));

    dynNotch.count = peakCount;
    dynNotch.minHz = 50;
    dynNotch.maxHz = 300;
    for (int p = 0; p < peakCount; p++) {
        peaks[p].bin = peakBins[p];
        peaks[p].value = peakValues[p];
        dynNotch.centerFreq[0][p] = 100.0f;
    }

    sdftStartBin = 1;
    sdftFloorStartBin = floorStartBin;
    sdftEndBin = endBin;
    sdftResolutionHz = 10.0f;
    pt1LooptimeS = 0.000125f;

    // STEP_WINDOW leaves the total power of the floor window in the threshold
    sdftNoiseThreshold = 0.0f;
    for (int bin = floorStartBin; bin <= endBin; bin++) {
        sdftNoiseThreshold += sdftData[bin];
    }

    state.step = STEP_CALC_FREQUENCIES;
    state.axis = 0;
    dynNotchProcess();

    return sdftNoiseThreshold;
}
