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

// Tests for the noise floor estimate in STEP_CALC_FREQUENCIES, on exact spectra.

#include <vector>

extern "C" {
int dynNotchTestBinCount(void);
float dynNotchTestNoiseThreshold(const float *spectrum, const int *peakBins, const float *peakValues,
                                 int peakCount, int floorStartBin, int endBin);
}

#include "gtest/gtest.h"

namespace {

constexpr int floorStart = 4;
constexpr int floorEnd = 32;
constexpr int floorBins = floorEnd - floorStart + 1;  // 29

// A flat spectrum of 1.0 in every bin
std::vector<float> flatSpectrum()
{
    return std::vector<float>(dynNotchTestBinCount(), 1.0f);
}

float noiseThreshold(const std::vector<float> &spectrum, std::vector<int> bins, std::vector<float> values)
{
    return dynNotchTestNoiseThreshold(spectrum.data(), bins.data(), values.data(),
                                      static_cast<int>(bins.size()), floorStart, floorEnd);
}

} // namespace

TEST(DynNotchNoiseFloorUnittest, SharedNeighbourIsSubtractedOnce)
{
    // Two peaks two bins apart share bin 13. Its power is large (two tones whose leakage adds up).
    std::vector<float> spectrum = flatSpectrum();
    spectrum[11] = 10.0f;
    spectrum[12] = 100.0f;
    spectrum[13] = 60.0f;   // shared neighbour, lower than both peaks
    spectrum[14] = 100.0f;
    spectrum[15] = 10.0f;
    const float threshold = noiseThreshold(spectrum, { 12, 14 }, { 100.0f, 100.0f });

    // Floor window total: 29 bins of 1.0, with bins 11..15 replaced -> 29 + 9 + 99 + 59 + 99 + 9 = 304.
    // Removed: peak 12: 0.75*10 + 100 + 0.75*60; peak 14: 100 + 0.75*10 (bin 13 is only taken out once).
    // 304 - 152.5 - 107.5 = 44, divided by (29 floor bins - 2 peaks) = 27, doubled.
    EXPECT_NEAR(2.0f * 44.0f / 27.0f, threshold, 1e-4f);

    // The estimate is a power average, so it can never be zero or negative.
    EXPECT_GT(threshold, 0.0f);
}

TEST(DynNotchNoiseFloorUnittest, SeparatePeaksKeepTheirOwnNeighbours)
{
    // Peaks three bins apart do not share a neighbour: every neighbour is subtracted.
    std::vector<float> spectrum = flatSpectrum();
    spectrum[11] = 10.0f;
    spectrum[12] = 100.0f;
    spectrum[13] = 10.0f;
    spectrum[14] = 10.0f;
    spectrum[15] = 100.0f;
    spectrum[16] = 10.0f;
    const float threshold = noiseThreshold(spectrum, { 12, 15 }, { 100.0f, 100.0f });

    // Window total 29 - 6 + 240 = 263, minus 2 * (7.5 + 100 + 7.5) = 33, over 27 bins, doubled.
    EXPECT_NEAR(2.0f * 33.0f / 27.0f, threshold, 1e-4f);
}

TEST(DynNotchNoiseFloorUnittest, PeakOnFirstFloorBinIsLeftOutOfTheSum)
{
    // A peak on the first floor bin has its lower neighbour outside the window and is not subtracted.
    std::vector<float> spectrum = flatSpectrum();
    spectrum[floorStart] = 50.0f;
    const float threshold = noiseThreshold(spectrum, { floorStart }, { 50.0f });

    // Nothing is subtracted and peakCount stays 0: (29 + 49) / 29, doubled.
    EXPECT_NEAR(2.0f * (floorBins + 49.0f) / floorBins, threshold, 1e-4f);
}
