/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that they will be
 * useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

// Stock (master) dynamic notch, with its public functions renamed so it can be linked
// next to the modified one and fed the same gyro samples.

#define dynNotchInit      refDynNotchInit
#define dynNotchPush      refDynNotchPush
#define dynNotchUpdate    refDynNotchUpdate
#define dynNotchFilter    refDynNotchFilter
#define isDynNotchActive  refIsDynNotchActive
#define getMaxFFT         refGetMaxFFT
#define resetMaxFFT       refResetMaxFFT
#define dynNotchGetInfo   refDynNotchGetInfo
#define dynNotchUpdateRateSupported refDynNotchUpdateRateSupported
#define sampleCount       refSampleCount

#include "dyn_notch_filter_stock_ref.inc"

#include <string.h>

// state as after a fresh boot, for the tests (the file-scope statics are visible here)
void refDynNotchTestReset(void)
{
    memset(&dynNotch, 0, sizeof(dynNotch));
    sampleIndex = 0;
    sampleCount = 0;
    sampleCountRcp = 0;
    memset(sampleAccumulator, 0, sizeof(sampleAccumulator));
    memset(sampleAvg, 0, sizeof(sampleAvg));
    memset(&state, 0, sizeof(state));
    memset(sdft, 0, sizeof(sdft));
    memset(peaks, 0, sizeof(peaks));
    memset(sdftData, 0, sizeof(sdftData));
    sdftNoiseThreshold = 0;
    sdftFloorStartBin = 0;
}
