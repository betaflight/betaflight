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

#pragma once

#include <stdbool.h>

#include "common/time.h"

#include "pg/dyn_notch.h"

#define DYN_NOTCH_COUNT_MAX 7

#ifdef USE_DYN_NOTCH_CUSTOM
// Why a group is off or reduced at runtime. The stored configuration is never modified.
#define DYN_NOTCH_GROUP_ZERO_COUNT  (1 << 0)  // count = 0
#define DYN_NOTCH_GROUP_MIN_GE_MAX  (1 << 1)  // min_hz >= max_hz
#define DYN_NOTCH_GROUP_OVERLAP     (1 << 2)  // group 2 band not above group 1 band
#define DYN_NOTCH_GROUP_TOTAL       (1 << 3)  // count reduced: total notches > DYN_NOTCH_COUNT_MAX
#define DYN_NOTCH_GROUP_NYQUIST     (1 << 4)  // max_hz lowered to Nyquist, or min_hz at/above Nyquist (off)
#define DYN_NOTCH_GROUP_NO_BINS     (1 << 5)  // no SDFT bin where a peak of this band can be detected

#define DYN_NOTCH_NO_GROUP 0xFF

typedef struct dynNotchGroupInfo_s {
    uint8_t  flags;
    uint8_t  configuredCount;
    uint8_t  count;           // notches actually used (0 = group off)
    uint8_t  firstSlot;       // index of the first notch of this group (FFT_FREQ debug channel = slot + 1)
    uint16_t minHz;
    uint16_t maxHz;
    uint16_t q;               // Q * 100
    uint8_t  firstBin;        // SDFT bins owned by the group
    uint8_t  lastBin;
    uint8_t  firstPeakBin;    // bins where a peak of this group can be detected (local max test needs both neighbours)
    uint8_t  lastPeakBin;
} dynNotchGroupInfo_t;

typedef struct dynNotchInfo_s {
    uint8_t  configuredMode;  // dynNotchMode_e
    bool     customActive;
    uint8_t  count;           // total notches per axis
    uint16_t looprateHz;
    uint16_t minHz;           // analysed range (union of the groups in CUSTOM)
    uint16_t maxHz;
    uint8_t  sampleCount;
    float    sdftSampleRateHz;
    float    sdftResolutionHz;
    uint8_t  startBin;
    uint8_t  endBin;
    dynNotchGroupInfo_t group[DYN_NOTCH_GROUP_COUNT];
} dynNotchInfo_t;

const dynNotchInfo_t *dynNotchGetInfo(void);
#endif


void dynNotchInit(const dynNotchConfig_t *config, const timeUs_t looptimeUs);
void dynNotchPush(const int axis, const float sample);
void dynNotchUpdate(void);
float dynNotchFilter(const int axis, float value);
bool isDynNotchActive(void);
int getMaxFFT(void);
void resetMaxFFT(void);
bool dynNotchUpdateRateSupported(const timeUs_t looptimeUs);
