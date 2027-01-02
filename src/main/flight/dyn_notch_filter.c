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

/* original work by Rav
 *
 * 2018_07 updated by ctzsnooze to post filter, wider Q, different peak detection
 * coding assistance and advice from DieHertz, Rav, eTracer
 * test pilots icr4sh, UAV Tech, Flint723
 *
 * 2021_02 updated by KarateBrot: switched FFT with SDFT, multiple notches per axis
 * test pilots: Sugar K, bizmar
 */

#include <math.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#ifdef USE_DYN_NOTCH_FILTER
#include "build/build_config.h"
#include "build/debug.h"

#include "common/axis.h"
#include "common/filter.h"
#include "common/maths.h"
#include "common/sdft.h"
#include "common/utils.h"

#include "config/feature.h"

#include "drivers/time.h"

#include "fc/core.h"

#include "sensors/gyro.h"

#include "dyn_notch_filter.h"

// SDFT_SAMPLE_SIZE defaults to 72 (common/sdft.h).
// We get 36 frequency bins from 72 consecutive data values, called SDFT_BIN_COUNT (common/sdft.h)
// Bin 0 is DC and can't be used.
// Only bins 1 to 35 are usable.

// A gyro sample is collected every PID loop.
// sampleCount recent gyro values are accumulated and averaged
// to ensure that 72 samples are collected at the right rate for the required SDFT bandwidth.

// For an 8k PID loop, at default 600hz max, 6 sequential gyro data points are averaged, SDFT runs 1333Hz.
// Upper limit of SDFT is half that frequency, eg 666Hz by default.
// At 8k, if user sets a max of 300Hz, int(8000/600) = 13, sdftSampleRateHz = 615Hz, range 307Hz.
// Note that lower max requires more samples to be averaged, increasing precision but taking longer to get enough samples.
// For Bosch at 3200Hz gyro, max of 600, int(3200/1200) = 2, sdftSampleRateHz = 1600, range to 800hz.
// For Bosch on XClass, better to set a max of 300, int(3200/600) = 5, sdftSampleRateHz = 640, range to 320Hz.

// When sampleIndex reaches sampleCount, the averaged gyro value is put into the corresponding SDFT.
// At 8k, with 600Hz max, sampleCount = 6, this happens every 6 * 0.125us, or every 0.75ms.
// Hence to completely replace all 72 samples of the SDFT input buffer with clean new data takes 54ms.

// The SDFT code is split into steps. It takes 4 PID loops to calculate the SDFT, track peaks and update the filters for one axis.
// Since there are three axes, it takes 12 PID loops to completely update all axes.
// At 8k, any one axis gets updated at 8000 / 12 or 666hz or every 1.5ms
// In this time, 2 points in the SDFT buffer will have changed.
// At 4k, it takes twice as long to update an axis, i.e. each axis updates only every 3ms.
// Four points in the buffer will have changed in that time, and each point will be the average of three samples.
// Hence output jitter at 4k is about four times worse than at 8k. At 2k output jitter is quite bad.

// Each SDFT output bin has width sdftSampleRateHz/72, ie 18.5Hz per bin at 1333Hz.
// Usable bandwidth is half this, ie 666Hz if sdftSampleRateHz is 1333Hz, i.e. bin 1 is 18.5Hz, bin 2 is 37.0Hz etc.

#define DYN_NOTCH_SMOOTH_HZ        4
#define DYN_NOTCH_CALC_TICKS       (XYZ_AXIS_COUNT * STEP_COUNT) // 3 axes and 4 steps per axis
#define DYN_NOTCH_OSD_MIN_THROTTLE 20
#define DYN_NOTCH_UPDATE_MIN_HZ    2000
#define DYN_NOTCH_FLOOR_MIN_HZ     60  // exclude freq range which contains quad motion from noise estimate

typedef enum {

    STEP_WINDOW,
    STEP_DETECT_PEAKS,
    STEP_CALC_FREQUENCIES,
    STEP_UPDATE_FILTERS,
    STEP_COUNT

} step_e;

typedef struct peak_s {

    int bin;
    float value;

} peak_t;

typedef struct state_s {

    // state machine step information
    int tick;
    int step;
    int axis;

} state_t;

typedef struct dynNotch_s {

    float q;
    float minHz;
    float maxHz;
    int count;

    int maxCenterFreq;
    float centerFreq[XYZ_AXIS_COUNT][DYN_NOTCH_COUNT_MAX];

    float dt;
    svfNotchFilter_t notch[XYZ_AXIS_COUNT][DYN_NOTCH_COUNT_MAX];

#ifdef USE_DYN_NOTCH_CUSTOM
    // CUSTOM mode: notch slots are grouped; each slot belongs to one group for good,
    // because the SVF bakes Q into its state (see svfNotchFilter_t).
    bool custom;
    int groupFirstSlot[DYN_NOTCH_GROUP_COUNT];
    int groupSlotCount[DYN_NOTCH_GROUP_COUNT];
    float slotQ[DYN_NOTCH_COUNT_MAX];
    float slotMinHz[DYN_NOTCH_COUNT_MAX];
    float slotMaxHz[DYN_NOTCH_COUNT_MAX];
#endif

} dynNotch_t;

// dynamic notch instance (singleton)
static FAST_DATA_ZERO_INIT dynNotch_t dynNotch;

// accumulator for oversampled data => less aliasing and noise
static FAST_DATA_ZERO_INIT int   sampleIndex;
STATIC_UNIT_TESTED FAST_DATA_ZERO_INIT int sampleCount;
static FAST_DATA_ZERO_INIT float sampleCountRcp;
static FAST_DATA_ZERO_INIT float sampleAccumulator[XYZ_AXIS_COUNT];

// downsampled data for frequency analysis
static FAST_DATA_ZERO_INIT float sampleAvg[XYZ_AXIS_COUNT];

// parameters for peak detection and frequency analysis
static FAST_DATA_ZERO_INIT state_t state;
static FAST_DATA_ZERO_INIT sdft_t  sdft[XYZ_AXIS_COUNT];
static FAST_DATA_ZERO_INIT peak_t  peaks[DYN_NOTCH_COUNT_MAX];
static FAST_DATA_ZERO_INIT float   sdftData[SDFT_BIN_COUNT];
static FAST_DATA_ZERO_INIT float   sdftSampleRateHz;
static FAST_DATA_ZERO_INIT float   sdftResolutionHz;
static FAST_DATA_ZERO_INIT int     sdftStartBin;
static FAST_DATA_ZERO_INIT int     sdftEndBin;
static FAST_DATA_ZERO_INIT int     sdftFloorStartBin;
static FAST_DATA_ZERO_INIT float   sdftNoiseThreshold;
static FAST_DATA_ZERO_INIT float   pt1LooptimeS;

// Reset the sampling buffers and the state machine
static void resetState(void);

#ifdef USE_DYN_NOTCH_CUSTOM
// SDFT bin -> owning group (DYN_NOTCH_NO_GROUP if none)
static FAST_DATA_ZERO_INIT uint8_t binGroup[SDFT_BIN_COUNT];
// effective layout, for the dyn_notch_info CLI command and the tests
static dynNotchInfo_t dynNotchInfo;

// Noise floor in CUSTOM mode: a bin shared by two peaks (peaks at b and b+2) is subtracted once,
// not 0.75 + 0.75 times (see upstream issue #15802). STANDARD keeps the stock estimate.
// Switchable only in unit tests, to compare CUSTOM with one group against stock bit for bit.
#ifdef UNIT_TEST
bool dynNotchCustomFloorFix = true;
#else
#define dynNotchCustomFloorFix true
#endif

const dynNotchInfo_t *dynNotchGetInfo(void)
{
    return &dynNotchInfo;
}

#ifdef UNIT_TEST
float dynNotchTestNoiseThreshold(void)
{
    return sdftNoiseThreshold;
}

int dynNotchTestPeakBin(int slot)
{
    return peaks[slot].bin;
}

float dynNotchTestSdftData(int bin)
{
    return sdftData[bin];
}

int dynNotchTestStep(void)
{
    return state.step;
}

int dynNotchTestFloorStartBin(void)
{
    return sdftFloorStartBin;
}

// complete state as after a fresh boot, so that tests can start several runs from the same point
void dynNotchTestReset(void)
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
#endif

// same SDFT set-up as stock dynNotchInit(), for the analysed range dynNotch.minHz..dynNotch.maxHz
static void dynNotchSetupSdftCustom(const float looprateHz)
{
    const float nyquistHz = looprateHz / 2.0f;

    sampleCount = MAX(1, nyquistHz / dynNotch.maxHz);
    sampleCountRcp = 1.0f / sampleCount;
    sdftSampleRateHz = looprateHz / sampleCount;
    sdftResolutionHz = sdftSampleRateHz / SDFT_SAMPLE_SIZE;
    sdftStartBin = MAX(1, lrintf(dynNotch.minHz / sdftResolutionHz));
    sdftEndBin = MIN(SDFT_BIN_COUNT - 1, lrintf(dynNotch.maxHz / sdftResolutionHz));

    sdftFloorStartBin = MAX(sdftStartBin, lrintf(DYN_NOTCH_FLOOR_MIN_HZ / sdftResolutionHz));
    if (sdftFloorStartBin > sdftEndBin - 3) {
        sdftFloorStartBin = sdftStartBin;
    }
}

static float distanceToBand(const float hz, const dynNotchGroupInfo_t *g)
{
    if (hz < g->minHz) {
        return g->minHz - hz;
    }
    if (hz > g->maxHz) {
        return hz - g->maxHz;
    }
    return 0.0f;
}

// Assigns SDFT bins to groups and finds, per group, the bins where a peak can be detected.
// Returns false if an active group has no such bin (that group is then switched off).
static bool dynNotchAssignBinsCustom(void)
{
    for (int bin = 0; bin < SDFT_BIN_COUNT; bin++) {
        binGroup[bin] = DYN_NOTCH_NO_GROUP;
    }

    for (int i = 0; i < DYN_NOTCH_GROUP_COUNT; i++) {
        dynNotchGroupInfo_t *g = &dynNotchInfo.group[i];
        if (g->count == 0) {
            continue;
        }
        // same rounding as stock sdftStartBin/sdftEndBin
        const int first = MAX(1, lrintf(g->minHz / sdftResolutionHz));
        const int last = MIN(SDFT_BIN_COUNT - 1, lrintf(g->maxHz / sdftResolutionHz));
        for (int bin = first; bin <= last; bin++) {
            if (binGroup[bin] == DYN_NOTCH_NO_GROUP) {
                binGroup[bin] = i;
            } else {
                // bin claimed by two groups: it goes to the group whose band contains (or is nearest to) the bin centre
                const float centreHz = bin * sdftResolutionHz;
                if (distanceToBand(centreHz, g) < distanceToBand(centreHz, &dynNotchInfo.group[binGroup[bin]])) {
                    binGroup[bin] = i;
                }
            }
        }
    }

    bool ok = true;
    for (int i = 0; i < DYN_NOTCH_GROUP_COUNT; i++) {
        dynNotchGroupInfo_t *g = &dynNotchInfo.group[i];
        if (g->count == 0) {
            continue;
        }
        g->firstBin = g->lastBin = g->firstPeakBin = g->lastPeakBin = 0;
        for (int bin = 1; bin < SDFT_BIN_COUNT; bin++) {
            if (binGroup[bin] != i) {
                continue;
            }
            if (g->firstBin == 0) {
                g->firstBin = bin;
            }
            g->lastBin = bin;
            // peak detection tests bins sdftStartBin + 1 .. sdftEndBin - 1 only
            if (bin > sdftStartBin && bin < sdftEndBin) {
                if (g->firstPeakBin == 0) {
                    g->firstPeakBin = bin;
                }
                g->lastPeakBin = bin;
            }
        }
        if (g->firstPeakBin == 0) {
            g->count = 0;
            g->flags |= DYN_NOTCH_GROUP_NO_BINS;
            ok = false;
        }
    }
    return ok;
}

static void dynNotchInitCustom(const dynNotchConfig_t *config, const timeUs_t looptimeUs)
{
    const float dt = looptimeUs * 1e-6f;
    const float looprateHz = 1e6f / looptimeUs;
    const float nyquistHz = looprateHz / 2.0f;

    // 1. Runtime checks. The stored configuration is never modified: fix the value, save, and the group is back.
    int total = 0;
    for (int i = 0; i < DYN_NOTCH_GROUP_COUNT; i++) {
        const dynNotchGroupConfig_t *c = &config->dyn_notch_group[i];
        dynNotchGroupInfo_t *g = &dynNotchInfo.group[i];
        g->configuredCount = c->count;
        g->count = c->count;
        g->minHz = c->min_hz;
        g->maxHz = c->max_hz;
        g->q = c->q;

        if (g->count == 0) {
            g->flags |= DYN_NOTCH_GROUP_ZERO_COUNT;
            continue;
        }
        if (g->minHz >= g->maxHz) {
            g->flags |= DYN_NOTCH_GROUP_MIN_GE_MAX;
            g->count = 0;
            continue;
        }
        if (g->maxHz > nyquistHz) {
            g->flags |= DYN_NOTCH_GROUP_NYQUIST;
            g->maxHz = nyquistHz;
            if (g->minHz >= g->maxHz) {
                g->count = 0;
                continue;
            }
        }
        if (i > 0 && dynNotchInfo.group[i - 1].count > 0 && g->minHz <= dynNotchInfo.group[i - 1].maxHz) {
            g->flags |= DYN_NOTCH_GROUP_OVERLAP;
            g->count = 0;
            continue;
        }
        if (total + g->count > DYN_NOTCH_COUNT_MAX) {
            g->flags |= DYN_NOTCH_GROUP_TOTAL;
            g->count = DYN_NOTCH_COUNT_MAX - total;
            if (g->count == 0) {
                continue;
            }
        }
        total += g->count;
    }

    // 2. SDFT over the union of the active bands, then bins to groups.
    //    If a band gets no usable bin, drop it and redo the layout without it.
    for (int attempt = 0; attempt <= DYN_NOTCH_GROUP_COUNT; attempt++) {
        bool any = false;
        for (int i = 0; i < DYN_NOTCH_GROUP_COUNT; i++) {
            const dynNotchGroupInfo_t *g = &dynNotchInfo.group[i];
            if (g->count == 0) {
                continue;
            }
            dynNotch.minHz = any ? MIN(dynNotch.minHz, g->minHz) : g->minHz;
            dynNotch.maxHz = any ? MAX(dynNotch.maxHz, g->maxHz) : g->maxHz;
            any = true;
        }
        if (!any) {
            dynNotch.count = 0;
            return;
        }
        dynNotchSetupSdftCustom(looprateHz);
        if (dynNotchAssignBinsCustom()) {
            break;
        }
    }

    // 3. Notch slots: contiguous per group, Q and limits of the group.
    int slot = 0;
    for (int i = 0; i < DYN_NOTCH_GROUP_COUNT; i++) {
        dynNotchGroupInfo_t *g = &dynNotchInfo.group[i];
        g->firstSlot = slot;
        dynNotch.groupFirstSlot[i] = slot;
        dynNotch.groupSlotCount[i] = g->count;
        for (int n = 0; n < g->count; n++, slot++) {
            dynNotch.slotQ[slot] = g->q / 100.0f;
            dynNotch.slotMinHz[slot] = g->minHz;
            dynNotch.slotMaxHz[slot] = g->maxHz;
        }
    }

    dynNotch.custom = true;
    dynNotch.count = slot;
    dynNotch.q = 0.0f;  // not used in CUSTOM
    dynNotch.dt = dt;
    dynNotch.maxCenterFreq = 0;
    pt1LooptimeS = DYN_NOTCH_CALC_TICKS / looprateHz;

    resetState();

    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        sdftInit(&sdft[axis], sdftStartBin, sdftEndBin, sampleCount);
    }

    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        for (int i = 0; i < DYN_NOTCH_GROUP_COUNT; i++) {
            const int first = dynNotch.groupFirstSlot[i];
            const int n = dynNotch.groupSlotCount[i];
            for (int k = 0; k < n; k++) {
                const int p = first + k;
                // spread evenly across the group band (same formula as stock, per group)
                dynNotch.centerFreq[axis][p] = (k + 0.5f) * (dynNotch.slotMaxHz[p] - dynNotch.slotMinHz[p]) / (float)n + dynNotch.slotMinHz[p];
                svfNotchInit(&dynNotch.notch[axis][p], dynNotch.centerFreq[axis][p], dt, dynNotch.slotQ[p]);
            }
        }
    }
}

static void dynNotchFillInfo(const float looprateHz)
{
    dynNotchInfo.customActive = dynNotch.custom;
    dynNotchInfo.count = dynNotch.count;
    dynNotchInfo.looprateHz = lrintf(looprateHz);
    dynNotchInfo.minHz = lrintf(dynNotch.minHz);
    dynNotchInfo.maxHz = lrintf(dynNotch.maxHz);
    dynNotchInfo.sampleCount = sampleCount;
    dynNotchInfo.sdftSampleRateHz = sdftSampleRateHz;
    dynNotchInfo.sdftResolutionHz = sdftResolutionHz;
    dynNotchInfo.startBin = sdftStartBin;
    dynNotchInfo.endBin = sdftEndBin;
}

// CUSTOM version of STEP_DETECT_PEAKS: same scan and peak test as stock,
// but each peak competes only for the slots of the group that owns its bin.
static FAST_CODE_NOINLINE void dynNotchDetectPeaksCustom(void)
{
    for (int p = 0; p < dynNotch.count; p++) {
        peaks[p].bin = 0;
        peaks[p].value = 0.0f;
    }

    for (int bin = (sdftStartBin + 1); bin < sdftEndBin; bin++) {
        if ((sdftData[bin] > sdftData[bin - 1]) && (sdftData[bin] > sdftData[bin + 1])) {
            const int group = binGroup[bin];
            if (group != DYN_NOTCH_NO_GROUP) {
                peak_t *groupPeaks = &peaks[dynNotch.groupFirstSlot[group]];
                const int n = dynNotch.groupSlotCount[group];
                for (int p = 0; p < n; p++) {
                    if (sdftData[bin] > groupPeaks[p].value) {
                        for (int k = n - 1; k > p; k--) {
                            groupPeaks[k] = groupPeaks[k - 1];
                        }
                        groupPeaks[p].bin = bin;
                        groupPeaks[p].value = sdftData[bin];
                        break;
                    }
                }
            }
            bin++; // If bin is peak, next bin can't be peak => skip it
        }
    }

    // Sort each group's peaks in ascending bin order, void peaks (bin = 0) stay at the end of the group
    for (int group = 0; group < DYN_NOTCH_GROUP_COUNT; group++) {
        peak_t *groupPeaks = &peaks[dynNotch.groupFirstSlot[group]];
        for (int p = dynNotch.groupSlotCount[group] - 1; p > 0; p--) {
            for (int k = 0; k < p; k++) {
                if (groupPeaks[k].bin > groupPeaks[k + 1].bin && groupPeaks[k + 1].bin != 0) {
                    peak_t temp = groupPeaks[k];
                    groupPeaks[k] = groupPeaks[k + 1];
                    groupPeaks[k + 1] = temp;
                }
            }
        }
    }
}

// CUSTOM version of STEP_CALC_FREQUENCIES: stock maths, per-slot band limits.
static FAST_CODE_NOINLINE void dynNotchCalcFrequenciesCustom(void)
{
    // Noise floor over [sdftFloorStartBin, sdftEndBin], as in STANDARD; peaks on or below the first floor bin are not subtracted
    int peakCount = 0;
    if (dynNotchCustomFloorFix) {
        // Peaks are in ascending bin order (per group, and groups are in ascending bands) and at least 2 bins apart,
        // so a shoulder bin shared with the previous peak is exactly bin - 1 == lastSubtracted.
        int lastSubtracted = 0;
        for (int p = 0; p < dynNotch.count; p++) {
            const int bin = peaks[p].bin;
            if (bin > sdftFloorStartBin) {
                if (bin - 1 > lastSubtracted) {
                    sdftNoiseThreshold -= 0.75f * sdftData[bin - 1];
                }
                sdftNoiseThreshold -= sdftData[bin];
                sdftNoiseThreshold -= 0.75f * sdftData[bin + 1];
                lastSubtracted = bin + 1;
                peakCount++;
            }
        }
    } else {
        for (int p = 0; p < dynNotch.count; p++) {
            if (peaks[p].bin > sdftFloorStartBin) {
                sdftNoiseThreshold -= 0.75f * sdftData[peaks[p].bin - 1];
                sdftNoiseThreshold -= sdftData[peaks[p].bin];
                sdftNoiseThreshold -= 0.75f * sdftData[peaks[p].bin + 1];
                peakCount++;
            }
        }
    }
    sdftNoiseThreshold /= sdftEndBin - sdftFloorStartBin - peakCount + 1;
    sdftNoiseThreshold *= 2.0f;

    for (int p = 0; p < dynNotch.count; p++) {
        if (peaks[p].bin != 0 && peaks[p].value > sdftNoiseThreshold) {
            float meanBin = peaks[p].bin;
            const float y0 = sdftData[peaks[p].bin - 1];
            const float y1 = sdftData[peaks[p].bin];
            const float y2 = sdftData[peaks[p].bin + 1];
            const float denom = 2.0f * (y0 - 2 * y1 + y2);
            if (denom != 0.0f) {
                meanBin += (y0 - y2) / denom;
            }
            // clamp to the band of the slot's group
            const float centerFreq = constrainf(meanBin * sdftResolutionHz, dynNotch.slotMinHz[p], dynNotch.slotMaxHz[p]);
            const float cutoffMult = constrainf(peaks[p].value / sdftNoiseThreshold, 1.0f, 10.0f);
            const float gain = pt1FilterGain(DYN_NOTCH_SMOOTH_HZ * cutoffMult, pt1LooptimeS);
            dynNotch.centerFreq[state.axis][p] += gain * (centerFreq - dynNotch.centerFreq[state.axis][p]);
        }
    }

    if (calculateThrottlePercentAbs() > DYN_NOTCH_OSD_MIN_THROTTLE) {
        for (int p = 0; p < dynNotch.count; p++) {
            dynNotch.maxCenterFreq = MAX(dynNotch.maxCenterFreq, dynNotch.centerFreq[state.axis][p]);
        }
    }

    if (state.axis == gyro.gyroDebugAxis) {
        for (int p = 0; p < dynNotch.count && p < DYN_NOTCH_COUNT_MAX; p++) {
            // debug channel 0 is reserved for pre DN gyro; group 1 slots first, then group 2
            DEBUG_SET(DEBUG_FFT_FREQ, p + 1, lrintf(dynNotch.centerFreq[state.axis][p]));  //!< [index:1..7] Notch {1|2|3|4|5|6|7} Center Frequency (dbg-axis) [unit:Hz]
        }
        DEBUG_SET(DEBUG_DYN_LPF, 1, lrintf(dynNotch.centerFreq[state.axis][0]));  //!< Notch 1 Center Frequency (dbg-axis) [unit:Hz]
    }
}

// CUSTOM version of the filter update: Q of the slot's group
static FAST_CODE_NOINLINE void dynNotchUpdateFiltersCustom(void)
{
    for (int p = 0; p < dynNotch.count; p++) {
        if (peaks[p].bin != 0 && peaks[p].value > sdftNoiseThreshold) {
            svfNotchUpdate(&dynNotch.notch[state.axis][p], dynNotch.centerFreq[state.axis][p], dynNotch.dt, dynNotch.slotQ[p]);
        }
    }
}
#endif // USE_DYN_NOTCH_CUSTOM

bool dynNotchUpdateRateSupported(const timeUs_t looptimeUs)
{
    return looptimeUs != 0 && looptimeUs <= (1000000U / DYN_NOTCH_UPDATE_MIN_HZ);
}

void dynNotchInit(const dynNotchConfig_t *config, const timeUs_t looptimeUs)
{
#ifdef USE_DYN_NOTCH_CUSTOM
    memset(&dynNotchInfo, 0, sizeof(dynNotchInfo));
    dynNotchInfo.configuredMode = config->dyn_notch_mode;
    dynNotchInfo.looprateHz = looptimeUs ? lrintf(1e6f / looptimeUs) : 0;
    dynNotch.custom = false;
    if (dynNotchUpdateRateSupported(looptimeUs) && config->dyn_notch_mode == DYN_NOTCH_MODE_CUSTOM) {
        dynNotchInitCustom(config, looptimeUs);
        dynNotchFillInfo(1e6f / looptimeUs);
        return;
    }
#endif

    // Disable dynamic notch if dynNotchUpdate() would run at less than 2kHz.
    // Use the integer looptime for the boundary check to avoid floating-point
    // rounding disabling the filter at exactly 500us / 2kHz.
    if (!dynNotchUpdateRateSupported(looptimeUs)) {
        dynNotch.count = 0;
        return;
    }

    const float dt = looptimeUs * 1e-6f;

    // dynNotchUpdate() is running at looprateHz (which is the PID looprate aka. 1e6f / gyro.targetLooptime)
    const float looprateHz = 1e6f / looptimeUs;
    const float nyquistHz = looprateHz / 2.0f;

    // If dynamic notch is available, initialise so it can be activated at any time
    dynNotch.q = config->dyn_notch_q / 100.0f;
    dynNotch.minHz = config->dyn_notch_min_hz;
    dynNotch.maxHz = MAX(dynNotch.minHz, config->dyn_notch_max_hz);
    dynNotch.maxHz = MIN(dynNotch.maxHz, nyquistHz); // Ensure to not go above the nyquist limit
    dynNotch.count = config->dyn_notch_count;
    dynNotch.dt = dt;
    dynNotch.maxCenterFreq = 0;

    // sampleCount = int(nyquistHz / maxHz) = int(1e6 / (2 * looptimeUs * maxHz)), computed in pure integer math.
    // A float quotient can land just below an exact integer (e.g. 3999.9998 / 500 -> 7 instead of 8), and with
    // -funsafe-math-optimizations the result may differ between compilers and targets.
    // The unclamped config max is used: if it exceeds nyquist the quotient is 0 and MAX() yields 1,
    // the same result as dividing by the nyquist-clamped dynNotch.maxHz.
    const uint32_t maxHzConfig = MAX(config->dyn_notch_min_hz, config->dyn_notch_max_hz);
    sampleCount = maxHzConfig ? MAX(1U, 1000000U / (2U * looptimeUs * maxHzConfig)) : 1; // maxHz = 600 & looprateHz = 8000 -> sampleCount = 6
    sampleCountRcp = 1.0f / sampleCount;

    sdftSampleRateHz = looprateHz / sampleCount;
    // eg 8k, user max 600hz, int(4000/600) = 6 (6.666), sdftSampleRateHz = 1333hz, range 666Hz
    // eg 4k, user max 600hz, int(2000/600) = 3 (3.333), sdftSampleRateHz = 1333hz, range 666Hz
    // eg 2k, user max 600hz, int(1000/600) = 1 (1.666)  sdftSampleRateHz = 2000hz, range 1000Hz
    // eg 2k, user max 400hz, int(1000/400) = 2 (2.5)    sdftSampleRateHz = 1000hz, range 500Hz
    // eg 1k, user max 600hz, int(500/500)  = 1 (1.0)    sdftSampleRateHz = 1000hz, range 500Hz
    // The upper limit of DN is always going to be the Nyquist frequency (= sampleRate / 2)

    sdftResolutionHz = sdftSampleRateHz / SDFT_SAMPLE_SIZE; // 18.5hz per bin at 8k and 600Hz maxHz
    sdftStartBin = MAX(1, lrintf(dynNotch.minHz / sdftResolutionHz)); // can't use bin 0 because it is DC.
    sdftEndBin = MIN(SDFT_BIN_COUNT - 1, lrintf(dynNotch.maxHz / sdftResolutionHz)); // can't use more than SDFT_BIN_COUNT bins.

    // The noise floor is averaged over [sdftFloorStartBin, sdftEndBin] to exclude the motion region
    // Fall back to the whole range if excluding it would leave too few bins to average
    sdftFloorStartBin = MAX(sdftStartBin, lrintf(DYN_NOTCH_FLOOR_MIN_HZ / sdftResolutionHz));
    if (sdftFloorStartBin > sdftEndBin - 3) {
        sdftFloorStartBin = sdftStartBin;
    }

    pt1LooptimeS = DYN_NOTCH_CALC_TICKS / looprateHz;

    resetState();

    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        sdftInit(&sdft[axis], sdftStartBin, sdftEndBin, sampleCount);
    }

    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        for (int p = 0; p < dynNotch.count; p++) {
            // any init value is fine, but evenly spreading centerFreqs across frequency range makes notches stick to peaks quicker
            dynNotch.centerFreq[axis][p] = (p + 0.5f) * (dynNotch.maxHz - dynNotch.minHz) / (float)dynNotch.count + dynNotch.minHz;
            svfNotchInit(&dynNotch.notch[axis][p], dynNotch.centerFreq[axis][p], dt, dynNotch.q);
        }
    }

#ifdef USE_DYN_NOTCH_CUSTOM
    dynNotchFillInfo(looprateHz);
#endif
}

static void resetState(void)
{
    sampleIndex = 0;
    state.tick = 0;
    state.step = 0;
    state.axis = 0;

    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        sampleAccumulator[axis] = 0.0f;
        sampleAvg[axis] = 0.0f;
    }

    for (int p = 0; p < DYN_NOTCH_COUNT_MAX; p++) {
        peaks[p].bin = 0;
        peaks[p].value = 0.0f;
    }
}

// Collect gyro data, to be downsampled and analysed in dynNotchUpdate() function
FAST_CODE void dynNotchPush(const int axis, const float sample)
{
    sampleAccumulator[axis] += sample;
}

static void dynNotchProcess(void);

// Downsample and analyse gyro data
FAST_CODE void dynNotchUpdate(void)
{
    // samples should have been pushed by `dynNotchPush`
    // if gyro sampling is > 1kHz, accumulate and average multiple gyro samples
    if (sampleIndex == sampleCount) {
        sampleIndex = 0;

        // calculate mean value of accumulated samples
        for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
            sampleAvg[axis] = sampleAccumulator[axis] * sampleCountRcp;
            sampleAccumulator[axis] = 0;
            if (axis == gyro.gyroDebugAxis) {
                DEBUG_SET(DEBUG_FFT, 2, lrintf(sampleAvg[axis]));  //!< Gyro Downsampled (dbg-axis) [unit:dps]
            }
        }

        // We need DYN_NOTCH_CALC_TICKS ticks to update all axes with newly sampled value
        // recalculation of filters takes 4 calls per axis => each filter gets updated every DYN_NOTCH_CALC_TICKS calls
        // at 8kHz PID loop rate this means 8kHz / 4 / 3 = 666Hz => update every 1.5ms
        // at 4kHz PID loop rate this means 4kHz / 4 / 3 = 333Hz => update every 3ms
        state.tick = DYN_NOTCH_CALC_TICKS;
    }

    // 2us @ F722
    // SDFT processing in batches to synchronize with incoming downsampled data
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        sdftPushBatch(&sdft[axis], sampleAvg[axis], sampleIndex);
    }
    sampleIndex++;

    // Find frequency peaks and update filters
    if (state.tick > 0) {
        dynNotchProcess();
        --state.tick;
    }
}

// Find frequency peaks and update filters
static FAST_CODE_NOINLINE_CRITICAL void dynNotchProcess(void)
{
    uint32_t startTime = 0;
    if (debugMode == DEBUG_FFT_TIME) {
        startTime = micros();
    }

    DEBUG_SET(DEBUG_FFT_TIME, 0, state.step);  //!< Active Calculation Step [enum:step_e]

    switch (state.step) {

        case STEP_WINDOW: // 4.1us (3-6us) @ F722
        {
            sdftWinSq(&sdft[state.axis], sdftData);

            // Get total vibrational power for the noise floor estimate in STEP_CALC_FREQUENCIES
            sdftNoiseThreshold = 0.0f;
            for (int bin = sdftFloorStartBin; bin <= sdftEndBin; bin++) {
                sdftNoiseThreshold += sdftData[bin];  // sdftData contains power spectral density
            }

            DEBUG_SET(DEBUG_FFT_TIME, 1, micros() - startTime);  //!< Step Duration [unit:us]

            break;
        }
        case STEP_DETECT_PEAKS: // 5.5us (4-7us) @ F722
        {
#ifdef USE_DYN_NOTCH_CUSTOM
            if (dynNotch.custom) {
                dynNotchDetectPeaksCustom();
                DEBUG_SET(DEBUG_FFT_TIME, 1, micros() - startTime);  //!< Step Duration [unit:us]
                break;
            }
#endif
            // Get memory ready for new peak data on current axis
            for (int p = 0; p < dynNotch.count; p++) {
                peaks[p].bin = 0;
                peaks[p].value = 0.0f;
            }

            // Search for N biggest peaks in frequency spectrum
            for (int bin = (sdftStartBin + 1); bin < sdftEndBin; bin++) {
                // Check if bin is peak
                if ((sdftData[bin] > sdftData[bin - 1]) && (sdftData[bin] > sdftData[bin + 1])) {
                    // Check if peak is big enough to be one of N biggest peaks.
                    // If so, insert peak and sort peaks in descending height order
                    for (int p = 0; p < dynNotch.count; p++) {
                        if (sdftData[bin] > peaks[p].value) {
                            for (int k = dynNotch.count - 1; k > p; k--) {
                                peaks[k] = peaks[k - 1];
                            }
                            peaks[p].bin = bin;
                            peaks[p].value = sdftData[bin];
                            break;
                        }
                    }
                    bin++; // If bin is peak, next bin can't be peak => skip it
                }
            }

            // Sort N biggest peaks in ascending bin order (example: 3, 8, 25, 0, 0, ..., 0)
            for (int p = dynNotch.count - 1; p > 0; p--) {
                for (int k = 0; k < p; k++) {
                    // Swap peaks but ignore swapping void peaks (bin = 0). This leaves
                    // void peaks at the end of peaks array without moving them
                    if (peaks[k].bin > peaks[k + 1].bin && peaks[k + 1].bin != 0) {
                        peak_t temp = peaks[k];
                        peaks[k] = peaks[k + 1];
                        peaks[k + 1] = temp;
                    }
                }
            }

            DEBUG_SET(DEBUG_FFT_TIME, 1, micros() - startTime);  //!< Step Duration [unit:us]

            break;
        }
        case STEP_CALC_FREQUENCIES: // 4.0us (2-7us) @ F722
        {
#ifdef USE_DYN_NOTCH_CUSTOM
            if (dynNotch.custom) {
                dynNotchCalcFrequenciesCustom();
                DEBUG_SET(DEBUG_FFT_TIME, 1, micros() - startTime);  //!< Step Duration [unit:us]
                break;
            }
#endif
            // Approximate noise floor (= average power spectral density in dyn notch range, excluding peaks)
            int peakCount = 0;
            for (int p = 0; p < dynNotch.count; p++) {
                if (peaks[p].bin > sdftFloorStartBin) { // a peak on the first floor bin has its lower neighbour outside the sum
                    sdftNoiseThreshold -= 0.75f * sdftData[peaks[p].bin - 1];
                    sdftNoiseThreshold -= sdftData[peaks[p].bin];
                    sdftNoiseThreshold -= 0.75f * sdftData[peaks[p].bin + 1];
                    peakCount++;
                }
            }
            sdftNoiseThreshold /= sdftEndBin - sdftFloorStartBin - peakCount + 1;

            // A noise threshold 2 times the noise floor prevents peak tracking being too sensitive to noise
            sdftNoiseThreshold *= 2.0f;

            for (int p = 0; p < dynNotch.count; p++) {

                // Only update dynNotch.centerFreq if there is a peak (ignore void peaks) and if peak is above noise floor
                if (peaks[p].bin != 0 && peaks[p].value > sdftNoiseThreshold) {

                    float meanBin = peaks[p].bin;

                    // Height of peak bin (y1) and shoulder bins (y0, y2)
                    const float y0 = sdftData[peaks[p].bin - 1];
                    const float y1 = sdftData[peaks[p].bin];
                    const float y2 = sdftData[peaks[p].bin + 1];

                    // Estimate true peak position aka. meanBin (fit parabola y(x) over y0, y1 and y2, solve dy/dx=0 for x)
                    const float denom = 2.0f * (y0 - 2 * y1 + y2);
                    if (denom != 0.0f) {
                        meanBin += (y0 - y2) / denom;
                    }

                    // Convert bin to frequency: freq = bin * binResoultion (bin 0 is 0Hz)
                    const float centerFreq = constrainf(meanBin * sdftResolutionHz, dynNotch.minHz, dynNotch.maxHz);

                    // PT1 style smoothing moves notch center freqs rapidly towards big peaks and slowly away, up to 10x faster
                    const float cutoffMult = constrainf(peaks[p].value / sdftNoiseThreshold, 1.0f, 10.0f);
                    const float gain = pt1FilterGain(DYN_NOTCH_SMOOTH_HZ * cutoffMult, pt1LooptimeS); // dynamic PT1 k value

                    // Finally update notch center frequency p on current axis
                    dynNotch.centerFreq[state.axis][p] += gain * (centerFreq - dynNotch.centerFreq[state.axis][p]);
                }
            }

            if(calculateThrottlePercentAbs() > DYN_NOTCH_OSD_MIN_THROTTLE) {
                for (int p = 0; p < dynNotch.count; p++) {
                    dynNotch.maxCenterFreq = MAX(dynNotch.maxCenterFreq, dynNotch.centerFreq[state.axis][p]);
                }
            }

            if (state.axis == gyro.gyroDebugAxis) {
                for (int p = 0; p < dynNotch.count && p < DYN_NOTCH_COUNT_MAX; p++) {
                    // debug channel 0 is reserved for pre DN gyro
                    DEBUG_SET(DEBUG_FFT_FREQ, p + 1, lrintf(dynNotch.centerFreq[state.axis][p]));  //!< [index:1..7] Notch {1|2|3|4|5|6|7} Center Frequency (dbg-axis) [unit:Hz]
                }
                DEBUG_SET(DEBUG_DYN_LPF, 1, lrintf(dynNotch.centerFreq[state.axis][0]));  //!< Notch 1 Center Frequency (dbg-axis) [unit:Hz]
            }

            DEBUG_SET(DEBUG_FFT_TIME, 1, micros() - startTime);  //!< Step Duration [unit:us]

            break;
        }
        case STEP_UPDATE_FILTERS: // 5.4us (2-9us) @ F722
        {
#ifdef USE_DYN_NOTCH_CUSTOM
            if (dynNotch.custom) {
                dynNotchUpdateFiltersCustom();
                DEBUG_SET(DEBUG_FFT_TIME, 1, micros() - startTime);  //!< Step Duration [unit:us]
                state.axis = (state.axis + 1) % XYZ_AXIS_COUNT;
                break;
            }
#endif
            for (int p = 0; p < dynNotch.count; p++) {
                // Only update notch filter coefficients if the corresponding peak got its center frequency updated in the previous step
                if (peaks[p].bin != 0 && peaks[p].value > sdftNoiseThreshold) {
                    svfNotchUpdate(&dynNotch.notch[state.axis][p], dynNotch.centerFreq[state.axis][p], dynNotch.dt, dynNotch.q);
                }
            }

            DEBUG_SET(DEBUG_FFT_TIME, 1, micros() - startTime);  //!< Step Duration [unit:us]

            state.axis = (state.axis + 1) % XYZ_AXIS_COUNT;
        }
    }

    state.step = (state.step + 1) % STEP_COUNT;
}

FAST_CODE float dynNotchFilter(const int axis, float value)
{
    for (int p = 0; p < dynNotch.count; p++) {
        value = svfNotchApply(&dynNotch.notch[axis][p], value);
    }

    return value;
}

bool isDynNotchActive(void)
{
    return dynNotch.count > 0;
}

int getMaxFFT(void)
{
    return dynNotch.maxCenterFreq;
}

void resetMaxFFT(void)
{
    dynNotch.maxCenterFreq = 0;
}

#endif // USE_DYN_NOTCH_FILTER
