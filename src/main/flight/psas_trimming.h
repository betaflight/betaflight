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

#include "psas.h"

typedef enum {
    TRIMMING_OFF,
    TRIMMING_FIX,
    TRIMMING_ADJUSTMENT,
} psasTrimmingState_e;

typedef struct psas_trimming_data_s {
    uint8_t enabledMask;
    uint8_t state;
    pt1Filter_t stickLowpass[XYZ_AXIS_COUNT];
    float deadband;
    float rate;
    float tauReset;
    float outputRange;
    uint8_t activeAxis;
    float stickFiltered[XYZ_AXIS_COUNT];
    float neutralPos[XYZ_AXIS_COUNT];
    float output[XYZ_AXIS_COUNT];
    uint32_t lastAdjustExitTimeUs; // micros() when ADJUSTMENT was last left
    bool hasLastAdjustExit;        // true if lastAdjustExitTimeUs is valid
    psasTrimEntryMode_e entryMode;
} psas_trimming_data_t;

void psasTrimmingInit(const psasProfile_t *psasProfile);
void psasTrimmingUpdate(void);
float getPsasTrimmingOutput(uint8_t axis);
uint8_t getPsasTrimmingState(void);
void setPsasTrimmingState(uint8_t state);
bool isPsasTrimmingChannelEnabled(uint8_t axis);
uint8_t getPsasTrimmingActiveChannel(void);
void psasTrimmingClearOutputIfOff(void);
void psasTrimmingResetStickFilters(void);
void psasTrimmingApplyEntryOffset(const float offsets[XYZ_AXIS_COUNT], const float pidPassDeflection[XYZ_AXIS_COUNT]);
psasTrimEntryMode_e getPsasTrimmingEntryMode(void);
uint8_t getPsasTrimmingRequestedState(void);
