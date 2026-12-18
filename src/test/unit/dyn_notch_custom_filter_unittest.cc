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

// Custom Dynamic Notch: host "replay" tests.
// Synthetic gyro signals are fed, sample by sample, in the same order as the firmware
// (gyro_filter_impl.c: push + filter per axis, then gyro.c: dynNotchUpdate()), to
// - the modified dyn_notch_filter.c, and
// - the unmodified master file (dyn_notch_filter_stock_ref.c), as reference.
// Notch centres are read from the FFT_FREQ debug channels, as in a Blackbox log.

#include <stdint.h>
#include <string.h>
#include <math.h>

extern "C" {
    #include "platform.h"
    #include "build/debug.h"
    #include "fc/core.h"
    #include "flight/dyn_notch_filter.h"
    #include "pg/dyn_notch.h"
    #include "sensors/gyro.h"
    #include "fc/runtime_config.h"

    // stock reference (renamed)
    void refDynNotchInit(const dynNotchConfig_t *config, const timeUs_t looptimeUs);
    void refDynNotchPush(const int axis, const float sample);
    void refDynNotchUpdate(void);
    float refDynNotchFilter(const int axis, float value);
    bool refIsDynNotchActive(void);

    void refDynNotchTestReset(void);

    extern bool dynNotchCustomFloorFix;
    float dynNotchTestNoiseThreshold(void);
    void dynNotchTestReset(void);
    int dynNotchTestPeakBin(int slot);
    float dynNotchTestSdftData(int bin);
    int dynNotchTestStep(void);
    int dynNotchTestFloorStartBin(void);

    // stubs
    int16_t debug[DEBUG16_VALUE_COUNT];
    uint8_t debugMode;
    gyro_t gyro;
    timeUs_t micros(void) { return 0; }
    uint8_t armingFlags;
    uint8_t calculateThrottlePercentAbs(void) { return 0; }
}

#include "gtest/gtest.h"

// gyro_init.c passes gyro.targetLooptime (integer microseconds) to dynNotchInit();
// the tests keep dt in seconds for the signal generator and convert it here
static const float DT_8K = 125 * 1e-6f;
static const float DT_3K2 = 312 * 1e-6f;   // BMI270 at 3.2 kHz, as on the bench FC
#define LOOPTIME_US(dt) ((timeUs_t)lrintf((dt) * 1e6f))

// ---------------------------------------------------------------------------
// test signal: sum of sines (frequency may change over time) + uniform noise
// ---------------------------------------------------------------------------
struct Tone {
    float amplitude;
    float (*freqAt)(float t);   // Hz as a function of time
    float fixedHz;
    float phase[XYZ_AXIS_COUNT];
};

class Signal {
public:
    explicit Signal(float noiseAmplitude, uint32_t seed = 12345) : noise(noiseAmplitude), lcg(seed) {}

    void addTone(float amplitude, float hz) { tones[toneCount++] = { amplitude, nullptr, hz, { 0.1f, 0.7f, 1.3f } }; }
    void addSweep(float amplitude, float (*freqAt)(float)) { tones[toneCount++] = { amplitude, freqAt, 0, { 0.2f, 0.9f, 1.6f } }; }

    // one gyro sample per axis
    void next(float dt, float out[XYZ_AXIS_COUNT])
    {
        for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
            float v = 0;
            for (int i = 0; i < toneCount; i++) {
                Tone &tone = tones[i];
                const float hz = tone.freqAt ? tone.freqAt(t) : tone.fixedHz;
                tone.phase[axis] += 2.0f * (float)M_PI * hz * dt;
                if (tone.phase[axis] > 2.0f * (float)M_PI) {
                    tone.phase[axis] -= 2.0f * (float)M_PI;
                }
                v += tone.amplitude * sinf(tone.phase[axis]);
            }
            lcg = lcg * 1664525u + 1013904223u;
            v += noise * (((lcg >> 8) & 0xFFFF) / 32768.0f - 1.0f);
            out[axis] = v;
        }
        t += dt;
    }

    float time(void) const { return t; }

private:
    Tone tones[8];
    int toneCount = 0;
    float noise;
    uint32_t lcg;
    float t = 0;
};

// ---------------------------------------------------------------------------
// harness
// ---------------------------------------------------------------------------
struct Impl {
    void (*init)(const dynNotchConfig_t *, const timeUs_t);
    void (*push)(const int, const float);
    void (*update)(void);
    float (*filter)(const int, float);
    bool (*active)(void);
};

static const Impl modified = { dynNotchInit, dynNotchPush, dynNotchUpdate, dynNotchFilter, isDynNotchActive };
static const Impl stockRef = { refDynNotchInit, refDynNotchPush, refDynNotchUpdate, refDynNotchFilter, refIsDynNotchActive };

// one PID loop, firmware order
static void tick(const Impl &impl, const float in[XYZ_AXIS_COUNT], float out[XYZ_AXIS_COUNT])
{
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        out[axis] = in[axis];
        if (impl.active()) {
            impl.push(axis, in[axis]);
            out[axis] = impl.filter(axis, in[axis]);
        }
    }
    if (impl.active()) {
        impl.update();
    }
}

static dynNotchConfig_t standardConfig(uint16_t minHz, uint16_t maxHz, uint16_t q, uint8_t count)
{
    dynNotchConfig_t c;
    memset(&c, 0, sizeof(c));
    c.dyn_notch_min_hz = minHz;
    c.dyn_notch_max_hz = maxHz;
    c.dyn_notch_q = q;
    c.dyn_notch_count = count;
    c.dyn_notch_mode = DYN_NOTCH_MODE_STANDARD;
    return c;
}

static dynNotchConfig_t customConfig(uint8_t n1, uint16_t min1, uint16_t max1, uint16_t q1,
                                     uint8_t n2, uint16_t min2, uint16_t max2, uint16_t q2)
{
    dynNotchConfig_t c = standardConfig(100, 600, 300, 3);   // stock fields: ignored in CUSTOM
    c.dyn_notch_mode = DYN_NOTCH_MODE_CUSTOM;
    c.dyn_notch_group[0] = { min1, max1, q1, n1 };
    c.dyn_notch_group[1] = { min2, max2, q2, n2 };
    return c;
}

static void currentCentres(int n, int centres[DYN_NOTCH_COUNT_MAX])
{
    for (int p = 0; p < n; p++) {
        centres[p] = debug[p + 1];   // FFT_FREQ: channel 0 = pre-DN gyro, 1..7 = notch centres
    }
}

// Runs the modified and the stock reference side by side; every output sample and every
// FFT_FREQ debug value must be bit-identical.
static void expectIdenticalToStock(const dynNotchConfig_t &modCfg, const dynNotchConfig_t &refCfg, float dt, Signal sig, int ticks)
{
    debugMode = DEBUG_FFT_FREQ;
    gyro.gyroDebugAxis = 0;
    dynNotchTestReset();
    refDynNotchTestReset();
    dynNotchTestReset();
    dynNotchInit(&modCfg, LOOPTIME_US(dt));
    refDynNotchInit(&refCfg, LOOPTIME_US(dt));

    int mismatches = 0;
    for (int i = 0; i < ticks; i++) {
        float in[XYZ_AXIS_COUNT], outMod[XYZ_AXIS_COUNT], outRef[XYZ_AXIS_COUNT];
        int16_t dbgMod[DEBUG16_VALUE_COUNT], dbgRef[DEBUG16_VALUE_COUNT];
        sig.next(dt, in);

        tick(stockRef, in, outRef);
        memcpy(dbgRef, debug, sizeof(debug));
        tick(modified, in, outMod);
        memcpy(dbgMod, debug, sizeof(debug));

        for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
            if (memcmp(&outMod[axis], &outRef[axis], sizeof(float)) != 0) {
                mismatches++;
            }
        }
        if (memcmp(dbgMod, dbgRef, sizeof(dbgMod)) != 0) {
            mismatches++;
        }
    }
    EXPECT_EQ(0, mismatches);
}

static Signal typicalQuad(void)
{
    Signal s(20.0f);
    s.addTone(60.0f, 160.0f);     // frame resonance
    s.addTone(120.0f, 290.0f);    // motor noise
    s.addTone(80.0f, 330.0f);
    s.addTone(50.0f, 420.0f);
    return s;
}

// ---------------------------------------------------------------------------
// 1. STANDARD and CUSTOM-with-one-group are stock, bit for bit
// ---------------------------------------------------------------------------
TEST(DynNotchCustomFilterTest, StandardIsStock_8k_Defaults)
{
    const dynNotchConfig_t c = standardConfig(100, 600, 300, 3);
    expectIdenticalToStock(c, c, DT_8K, typicalQuad(), 40000);
}

TEST(DynNotchCustomFilterTest, StandardIsStock_3k2_BenchConfig)
{
    const dynNotchConfig_t c = standardConfig(90, 450, 400, 3);   // dyn_notch_* of the bench FC
    expectIdenticalToStock(c, c, DT_3K2, typicalQuad(), 20000);
}

TEST(DynNotchCustomFilterTest, StandardIgnoresCustomFields)
{
    dynNotchConfig_t c = customConfig(2, 100, 200, 400, 2, 201, 500, 500);
    c.dyn_notch_mode = DYN_NOTCH_MODE_STANDARD;
    expectIdenticalToStock(c, standardConfig(100, 600, 300, 3), DT_8K, typicalQuad(), 20000);
}

TEST(DynNotchCustomFilterTest, CustomOneGroupIsStock_WithoutFloorFix)
{
    dynNotchCustomFloorFix = false;
    expectIdenticalToStock(customConfig(3, 100, 600, 300, 0, 201, 500, 500), standardConfig(100, 600, 300, 3), DT_8K, typicalQuad(), 40000);
    expectIdenticalToStock(customConfig(3, 90, 450, 400, 0, 201, 500, 500), standardConfig(90, 450, 400, 3), DT_3K2, typicalQuad(), 20000);
    dynNotchCustomFloorFix = true;
}

// ---------------------------------------------------------------------------
// 2. layout: bins owned by each group
// ---------------------------------------------------------------------------
TEST(DynNotchCustomFilterTest, Layout_8k_Example)
{
    const dynNotchConfig_t c = customConfig(2, 100, 200, 400, 2, 201, 500, 500);
    dynNotchTestReset();
    dynNotchInit(&c, LOOPTIME_US(DT_8K));
    const dynNotchInfo_t *info = dynNotchGetInfo();

    EXPECT_TRUE(info->customActive);
    EXPECT_EQ(4, info->count);
    // 125 us -> exactly 8000 Hz since #16042: 4000 / 500 -> sampleCount 8, 1000 Hz / 72 = 13.89 Hz per bin
    EXPECT_EQ(8, info->sampleCount);
    EXPECT_NEAR(13.89f, info->sdftResolutionHz, 0.01f);
    EXPECT_EQ(7, info->startBin);
    EXPECT_EQ(35, info->endBin);                  // SDFT_BIN_COUNT - 1 (486 Hz)
    // bin 14 (194.4 Hz) is claimed by both groups: its centre is inside G1's band
    EXPECT_EQ(7,  info->group[0].firstBin);
    EXPECT_EQ(14, info->group[0].lastBin);
    EXPECT_EQ(8,  info->group[0].firstPeakBin);   // 111 Hz
    EXPECT_EQ(14, info->group[0].lastPeakBin);    // 194 Hz
    EXPECT_EQ(15, info->group[1].firstBin);
    EXPECT_EQ(35, info->group[1].lastBin);
    EXPECT_EQ(15, info->group[1].firstPeakBin);   // 208 Hz
    EXPECT_EQ(34, info->group[1].lastPeakBin);    // 472 Hz
    EXPECT_EQ(0, info->group[0].firstSlot);
    EXPECT_EQ(2, info->group[1].firstSlot);
}

TEST(DynNotchCustomFilterTest, Layout_3k2_Example)
{
    const dynNotchConfig_t c = customConfig(2, 100, 200, 400, 2, 201, 500, 500);
    dynNotchTestReset();
    dynNotchInit(&c, LOOPTIME_US(DT_3K2));
    const dynNotchInfo_t *info = dynNotchGetInfo();

    EXPECT_EQ(3, info->sampleCount);
    EXPECT_NEAR(14.84f, info->sdftResolutionHz, 0.01f);
    EXPECT_EQ(7, info->startBin);
    EXPECT_EQ(34, info->endBin);
    EXPECT_EQ(7,  info->group[0].firstBin);
    EXPECT_EQ(13, info->group[0].lastBin);   // 200/14.84 = 13.48 -> 13
    EXPECT_EQ(14, info->group[1].firstBin);  // 201/14.84 = 13.55 -> 14, no contested bin
    EXPECT_EQ(34, info->group[1].lastBin);
    EXPECT_EQ(8,  info->group[0].firstPeakBin);
    EXPECT_EQ(33, info->group[1].lastPeakBin);
}

// ---------------------------------------------------------------------------
// 3. each group follows the peaks of its own band
// ---------------------------------------------------------------------------
static void runAndCollect(const dynNotchConfig_t &c, float dt, Signal &sig, float seconds, int n,
                          int finalCentres[DYN_NOTCH_COUNT_MAX], int minC[DYN_NOTCH_COUNT_MAX], int maxC[DYN_NOTCH_COUNT_MAX], float settleS = 0.5f)
{
    debugMode = DEBUG_FFT_FREQ;
    gyro.gyroDebugAxis = 0;
    memset(debug, 0, sizeof(debug));
    dynNotchTestReset();
    dynNotchInit(&c, LOOPTIME_US(dt));
    for (int p = 0; p < n; p++) {
        minC[p] = 100000;
        maxC[p] = -1;
    }
    const int ticks = seconds / dt;
    for (int i = 0; i < ticks; i++) {
        float in[XYZ_AXIS_COUNT], out[XYZ_AXIS_COUNT];
        sig.next(dt, in);
        tick(modified, in, out);
        if (sig.time() > settleS) {
            int c[DYN_NOTCH_COUNT_MAX];
            currentCentres(n, c);
            for (int p = 0; p < n; p++) {
                minC[p] = MIN(minC[p], c[p]);
                maxC[p] = MAX(maxC[p], c[p]);
            }
        }
    }
    currentCentres(n, finalCentres);
}

static int nearestDistance(const int centres[], int n, float hz)
{
    int best = 100000;
    for (int p = 0; p < n; p++) {
        best = MIN(best, (int)fabsf(centres[p] - hz));
    }
    return best;
}

TEST(DynNotchCustomFilterTest, StandardMissesWeakResonance_CustomCatchesIt)
{
    // weak frame resonance at 166.7 Hz (on SDFT bin 12 at 8 kHz), four strong motor peaks between 280 and 420 Hz.
    // The noise threshold is shared by all groups: halfway between two bins (e.g. 160 Hz) the Hann window
    // loses enough of this weak peak to keep it under that threshold, in STANDARD and in CUSTOM alike.
    int fin[7], mn[7], mx[7];
    Signal quad(20.0f);
    quad.addTone(40.0f, 166.7f);     // the weakest peak
    quad.addTone(120.0f, 290.0f);
    quad.addTone(100.0f, 330.0f);
    quad.addTone(90.0f, 370.0f);
    quad.addTone(80.0f, 420.0f);

    Signal s1 = quad;
    runAndCollect(standardConfig(100, 500, 400, 4), DT_8K, s1, 3.0f, 4, fin, mn, mx);
    EXPECT_GT(nearestDistance(fin, 4, 166.7f), 40);     // STANDARD: all 4 notches on the motor peaks

    Signal s2 = quad;
    runAndCollect(customConfig(2, 100, 200, 400, 2, 201, 500, 500), DT_8K, s2, 3.0f, 4, fin, mn, mx);
    EXPECT_LE(nearestDistance(fin, 2, 166.7f), 6);      // CUSTOM: a G1 notch sits on the resonance
    EXPECT_LE(nearestDistance(&fin[2], 2, 290.0f), 8);  // G2 on the two strongest motor peaks
    EXPECT_LE(nearestDistance(&fin[2], 2, 330.0f), 8);
}

TEST(DynNotchCustomFilterTest, NotchesNeverLeaveTheirBand)
{
    int fin[7], mn[7], mx[7];
    Signal s(40.0f);
    s.addTone(100.0f, 150.0f);
    s.addTone(150.0f, 205.0f);   // just above the boundary
    s.addTone(150.0f, 250.0f);
    s.addTone(80.0f, 480.0f);
    runAndCollect(customConfig(2, 100, 200, 400, 2, 201, 500, 500), DT_8K, s, 4.0f, 4, fin, mn, mx, 0.05f);
    for (int p = 0; p < 2; p++) {
        EXPECT_GE(mn[p], 100);
        EXPECT_LE(mx[p], 200);
    }
    for (int p = 2; p < 4; p++) {
        EXPECT_GE(mn[p], 201);
        EXPECT_LE(mx[p], 500);
    }
}

// ---------------------------------------------------------------------------
// 4. resonance moving across the boundary: 195 <-> 210 Hz
// ---------------------------------------------------------------------------
static float sweep195to210(float t)
{
    return 202.5f + 7.5f * sinf(2.0f * (float)M_PI * 0.5f * t);   // 2 s period
}

static float fastSweep195to210(float t)
{
    return 202.5f + 7.5f * sinf(2.0f * (float)M_PI * 8.0f * t);   // 125 ms period: faster than the 72 ms SDFT window can follow
}

struct CrossingResult {
    float trackedFraction;   // fraction of time some notch is within 8 Hz of the resonance
    float residualRatio;     // RMS out / RMS in, resonance only
    int g1Max;
    int g2Min;
};

static CrossingResult runCrossing(const dynNotchConfig_t &c, float (*freqAt)(float), int n)
{
    debugMode = DEBUG_FFT_FREQ;
    gyro.gyroDebugAxis = 0;
    dynNotchTestReset();
    dynNotchInit(&c, LOOPTIME_US(DT_8K));
    Signal s(5.0f);
    s.addSweep(150.0f, freqAt);

    CrossingResult r = { 0, 0, -1, 100000 };
    int tracked = 0, counted = 0;
    double sumIn = 0, sumOut = 0;
    const int ticks = 10.0f / DT_8K;
    for (int i = 0; i < ticks; i++) {
        float in[XYZ_AXIS_COUNT], out[XYZ_AXIS_COUNT];
        const float hz = freqAt(s.time());
        s.next(DT_8K, in);
        tick(modified, in, out);
        if (s.time() > 1.0f) {
            int cen[DYN_NOTCH_COUNT_MAX];
            currentCentres(n, cen);
            counted++;
            if (nearestDistance(cen, n, hz) <= 8) {
                tracked++;
            }
            sumIn += in[0] * in[0];
            sumOut += out[0] * out[0];
            if (c.dyn_notch_mode == DYN_NOTCH_MODE_CUSTOM) {
                r.g1Max = MAX(r.g1Max, MAX(cen[0], cen[1]));
                r.g2Min = MIN(r.g2Min, MIN(cen[2], cen[3]));
            }
        }
    }
    r.trackedFraction = (float)tracked / counted;
    r.residualRatio = sqrt(sumOut / sumIn);
    return r;
}

TEST(DynNotchCustomFilterTest, ResonanceCrossingTheBoundary)
{
    const dynNotchConfig_t custom = customConfig(2, 100, 200, 400, 2, 201, 500, 500);
    const dynNotchConfig_t standard = standardConfig(100, 500, 400, 4);

    const CrossingResult slowC = runCrossing(custom, sweep195to210, 4);
    const CrossingResult slowS = runCrossing(standard, sweep195to210, 4);
    const CrossingResult fastC = runCrossing(custom, fastSweep195to210, 4);
    const CrossingResult fastS = runCrossing(standard, fastSweep195to210, 4);

    printf("[ crossing ] slow 195<->210 (0.5 Hz): CUSTOM tracked %.0f%% residual %.2f | STANDARD tracked %.0f%% residual %.2f\n",
        slowC.trackedFraction * 100, slowC.residualRatio, slowS.trackedFraction * 100, slowS.residualRatio);
    printf("[ crossing ] fast 195<->210 (8 Hz):   CUSTOM tracked %.0f%% residual %.2f | STANDARD tracked %.0f%% residual %.2f\n",
        fastC.trackedFraction * 100, fastC.residualRatio, fastS.trackedFraction * 100, fastS.residualRatio);
    printf("[ crossing ] CUSTOM G1 max %d Hz, G2 min %d Hz\n", MAX(slowC.g1Max, fastC.g1Max), MIN(slowC.g2Min, fastC.g2Min));

    // groups never leave their band
    EXPECT_LE(slowC.g1Max, 200);
    EXPECT_GE(slowC.g2Min, 201);
    EXPECT_LE(fastC.g1Max, 200);
    EXPECT_GE(fastC.g2Min, 201);
    // the hand-over between groups keeps the resonance attenuated about as well as STANDARD
    EXPECT_GE(slowC.trackedFraction, 0.85f);
    EXPECT_LE(slowC.residualRatio, slowS.residualRatio * 1.25f);
    EXPECT_LE(fastC.residualRatio, fastS.residualRatio * 1.25f);
}

// ---------------------------------------------------------------------------
// 5. missing peaks: notches hold their frequency
// ---------------------------------------------------------------------------
// While the SDFT window fills (first ~60 ms) the spectrum is a transient and any notch may move.
// After that, a group with no peak above the noise threshold in its band does not move.
TEST(DynNotchCustomFilterTest, GroupWithoutPeaksHoldsAfterStartup)
{
    int fin[7], mn[7], mx[7];
    Signal s(20.0f);
    s.addTone(150.0f, 300.0f);   // only a G2 peak
    runAndCollect(customConfig(2, 100, 200, 400, 2, 201, 500, 500), DT_8K, s, 4.0f, 4, fin, mn, mx, 1.0f);
    for (int p = 0; p < 2; p++) {
        EXPECT_EQ(mn[p], mx[p]);   // held for 3 s
        EXPECT_GE(mn[p], 100);
        EXPECT_LE(mx[p], 200);
    }
    EXPECT_LE(nearestDistance(&fin[2], 2, 300.0f), 5);
}

static float toneThenSilence(float t)
{
    return t < 2.0f ? 300.0f : 0.0f;
}

TEST(DynNotchCustomFilterTest, NotchHoldsWhenPeakDisappears)
{
    debugMode = DEBUG_FFT_FREQ;
    gyro.gyroDebugAxis = 0;
    const dynNotchConfig_t c = customConfig(2, 100, 200, 400, 2, 201, 500, 500);
    dynNotchTestReset();
    dynNotchInit(&c, LOOPTIME_US(DT_8K));
    Signal s(0.0f);
    s.addSweep(150.0f, toneThenSilence);
    int beforeStop[7] = { 0 }, afterFlush[7] = { 0 }, cen[7];
    for (int i = 0; i < (int)(4.0f / DT_8K); i++) {
        float in[3], out[3];
        s.next(DT_8K, in);
        if (s.time() >= 2.0f) {
            in[0] = in[1] = in[2] = 0.0f;   // resonance gone
        }
        tick(modified, in, out);
        if (fabsf(s.time() - 1.99f) < DT_8K / 2) {
            currentCentres(4, beforeStop);
        }
        if (fabsf(s.time() - 2.2f) < DT_8K / 2) {   // SDFT window (63 ms) flushed
            currentCentres(4, afterFlush);
        }
    }
    currentCentres(4, cen);
    EXPECT_LE(nearestDistance(&beforeStop[2], 2, 300.0f), 5);
    EXPECT_LE(nearestDistance(&afterFlush[2], 2, 300.0f), 15);   // still where the resonance was (within ~1 bin, 13.9 Hz)
    EXPECT_EQ(0, memcmp(afterFlush, cen, sizeof(int) * 4));       // and nothing moves for the next 1.8 s
}

// ---------------------------------------------------------------------------
// 6. runtime checks (stored configuration never modified)
// ---------------------------------------------------------------------------
TEST(DynNotchCustomFilterTest, OverlappingBandsSwitchGroup2Off)
{
    const dynNotchConfig_t c = customConfig(2, 100, 220, 400, 2, 201, 500, 500);
    dynNotchTestReset();
    dynNotchInit(&c, LOOPTIME_US(DT_8K));
    const dynNotchInfo_t *info = dynNotchGetInfo();
    EXPECT_EQ(2, info->count);
    EXPECT_EQ(0, info->group[1].count);
    EXPECT_TRUE(info->group[1].flags & DYN_NOTCH_GROUP_OVERLAP);
    EXPECT_EQ(220, info->maxHz);   // analysed range is G1 only
}

TEST(DynNotchCustomFilterTest, TooManyNotchesReducesGroup2)
{
    const dynNotchConfig_t c = customConfig(5, 100, 200, 400, 4, 201, 500, 500);
    dynNotchTestReset();
    dynNotchInit(&c, LOOPTIME_US(DT_8K));
    const dynNotchInfo_t *info = dynNotchGetInfo();
    EXPECT_EQ(7, info->count);
    EXPECT_EQ(5, info->group[0].count);
    EXPECT_EQ(2, info->group[1].count);
    EXPECT_EQ(4, info->group[1].configuredCount);
    EXPECT_TRUE(info->group[1].flags & DYN_NOTCH_GROUP_TOTAL);
}

TEST(DynNotchCustomFilterTest, MinNotBelowMaxSwitchesGroupOff)
{
    const dynNotchConfig_t c = customConfig(2, 300, 200, 400, 2, 201, 500, 500);
    dynNotchTestReset();
    dynNotchInit(&c, LOOPTIME_US(DT_8K));
    const dynNotchInfo_t *info = dynNotchGetInfo();
    EXPECT_EQ(0, info->group[0].count);
    EXPECT_TRUE(info->group[0].flags & DYN_NOTCH_GROUP_MIN_GE_MAX);
    EXPECT_EQ(2, info->group[1].count);   // G1 off: no overlap check against it
    EXPECT_EQ(0, info->group[1].firstSlot);
}

TEST(DynNotchCustomFilterTest, BandTooNarrowSwitchesGroupOffAndRedoesLayout)
{
    // G2 201-203 Hz: union 100-203 Hz -> 5.85 Hz/bin; G2 gets bins 34-35, bin 34 (198.8 Hz) goes to G1,
    // bin 35 is the last analysed bin and cannot be a peak -> G2 off, layout redone for G1 alone
    const dynNotchConfig_t c = customConfig(2, 100, 200, 400, 2, 201, 203, 500);
    dynNotchTestReset();
    dynNotchInit(&c, LOOPTIME_US(DT_8K));
    const dynNotchInfo_t *info = dynNotchGetInfo();
    EXPECT_EQ(0, info->group[1].count);
    EXPECT_TRUE(info->group[1].flags & DYN_NOTCH_GROUP_NO_BINS);
    EXPECT_EQ(2, info->count);
    EXPECT_EQ(200, info->maxHz);   // layout redone for G1 alone: finer resolution
    EXPECT_LT(info->sdftResolutionHz, 6.0f);
}

TEST(DynNotchCustomFilterTest, AllGroupsOffMeansNoDynamicNotch)
{
    const dynNotchConfig_t c = customConfig(0, 100, 200, 400, 0, 201, 500, 500);
    dynNotchTestReset();
    dynNotchInit(&c, LOOPTIME_US(DT_8K));
    EXPECT_FALSE(isDynNotchActive());
}

TEST(DynNotchCustomFilterTest, Below2kHzOffAsStock)
{
    const dynNotchConfig_t c = customConfig(2, 100, 200, 400, 2, 201, 500, 500);
    dynNotchTestReset();
    dynNotchInit(&c, 501);   // just below 2 kHz: off, as STANDARD
    EXPECT_FALSE(isDynNotchActive());
    dynNotchInit(&c, 500);   // exactly 2 kHz: on, as STANDARD since #15710
    EXPECT_TRUE(isDynNotchActive());
}

// ---------------------------------------------------------------------------
// 7. noise floor with close peaks (#15802)
// ---------------------------------------------------------------------------
// After each STEP_CALC_FREQUENCIES the threshold is recomputed here from the same spectrum and peaks,
// with both formulas, and compared with the implementation. Close peaks occur with two tones 2-3 bins apart
// whose levels change over time.
static float doubleTone(float t)
{
    return 11.0f * 15.873f + 2.5f * 15.873f * (0.5f + 0.5f * sinf(2.0f * (float)M_PI * 0.7f * t));
}

TEST(DynNotchCustomFilterTest, NoiseFloorFormula)
{
    for (int fix = 0; fix <= 1; fix++) {
        dynNotchCustomFloorFix = fix;
        debugMode = DEBUG_NONE;
        const dynNotchConfig_t c = customConfig(2, 100, 200, 400, 2, 201, 500, 500);
        dynNotchTestReset();
        dynNotchInit(&c, LOOPTIME_US(DT_8K));
        const dynNotchInfo_t *info = dynNotchGetInfo();

        Signal s(30.0f);
        s.addTone(200.0f, 11 * 15.873f);   // bin 11, G1
        s.addSweep(160.0f, doubleTone);    // moves between bin 13.5 and 11

        int checked = 0, sharedShoulders = 0, worseWithoutFix = 0;
        for (int i = 0; i < (int)(6.0f / DT_8K); i++) {
            float in[3], out[3];
            s.next(DT_8K, in);
            const bool calcNext = dynNotchTestStep() == 2;   // STEP_CALC_FREQUENCIES runs in this tick, if a tick runs
            // sum over the floor window, as STEP_WINDOW does
            const int floorStart = dynNotchTestFloorStartBin();
            float total = 0;
            for (int b = floorStart; b <= info->endBin; b++) {
                total += dynNotchTestSdftData(b);
            }
            tick(modified, in, out);
            if (!calcNext || dynNotchTestStep() != 3) {
                continue;   // CALC did not run in this tick
            }
            // recompute both estimates from the spectrum and peaks the implementation used
            float stock = total, fixed = total;
            int peakCount = 0, last = 0;
            bool shared = false;
            for (int p = 0; p < info->count; p++) {
                const int b = dynNotchTestPeakBin(p);
                if (b <= floorStart) {
                    continue;   // no peak, or on/below the first floor bin: not subtracted
                }
                const float y0 = dynNotchTestSdftData(b - 1), y1 = dynNotchTestSdftData(b), y2 = dynNotchTestSdftData(b + 1);
                stock -= 0.75f * y0 + y1 + 0.75f * y2;
                if (b - 1 > last) {
                    fixed -= 0.75f * y0;
                } else {
                    shared = true;
                }
                fixed -= y1 + 0.75f * y2;
                last = b + 1;
                peakCount++;
            }
            const float denom = info->endBin - floorStart - peakCount + 1;
            const float expected = 2.0f * (fix ? fixed : stock) / denom;
            EXPECT_NEAR(expected, dynNotchTestNoiseThreshold(), fabsf(expected) * 1e-3f + 1.0f);
            checked++;
            if (shared) {
                sharedShoulders++;
                if (stock < fixed) {
                    worseWithoutFix++;
                }
            }
        }
        printf("[ floor ] fix %d: %d estimates checked, %d with a shared shoulder bin (stock estimate lower in %d)\n",
            fix, checked, sharedShoulders, worseWithoutFix);
        EXPECT_GT(checked, 1000);
        EXPECT_GT(sharedShoulders, 0);
    }
    dynNotchCustomFloorFix = true;
}

// ---------------------------------------------------------------------------
// Runtime re-init (MSP_SET_FILTER_CONFIG -> gyroInitFilters() -> dynNotchInit())
// ---------------------------------------------------------------------------
// Saving from the PID Tuning tab re-initialises the dynamic notch while the loop is running.
// After that re-init the notch must behave exactly as after a fresh boot with the new settings,
// whatever point of the accumulation / state machine the old settings had reached.
// STANDARD gets this from resetState() (#15590); these tests check that CUSTOM, and switching
// between the modes, behave the same way.

static int recordRun(const dynNotchConfig_t *before, int ticksBefore, const dynNotchConfig_t &after,
                     float dt, int ticks, float *out, int16_t *dbg)
{
    debugMode = DEBUG_FFT_FREQ;
    gyro.gyroDebugAxis = 0;
    memset(debug, 0, sizeof(debug));
    dynNotchTestReset();

    float in[XYZ_AXIS_COUNT], o[XYZ_AXIS_COUNT];
    if (before) {
        dynNotchInit(before, LOOPTIME_US(dt));
        Signal warmup = typicalQuad();
        for (int i = 0; i < ticksBefore; i++) {
            warmup.next(dt, in);
            tick(modified, in, o);
        }
    }

    // debug channels only hold the last value written; start both runs from the same values
    memset(debug, 0, sizeof(debug));
    dynNotchInit(&after, LOOPTIME_US(dt));   // fresh boot, or the save from the GUI
    Signal s = typicalQuad();
    for (int i = 0; i < ticks; i++) {
        s.next(dt, in);
        tick(modified, in, &out[i * XYZ_AXIS_COUNT]);
        memcpy(&dbg[i * DEBUG16_VALUE_COUNT], debug, sizeof(debug));
    }
    return dynNotchTestStep();
}

static void expectReinitLikeFreshBoot(const dynNotchConfig_t &before, const dynNotchConfig_t &after, float dt)
{
    const int ticks = 2000;
    static float outFresh[2000 * XYZ_AXIS_COUNT], outReinit[2000 * XYZ_AXIS_COUNT];
    static int16_t dbgFresh[2000 * DEBUG16_VALUE_COUNT], dbgReinit[2000 * DEBUG16_VALUE_COUNT];

    recordRun(nullptr, 0, after, dt, ticks, outFresh, dbgFresh);

    // every phase of the old accumulation (sampleIndex) and of the old state machine
    for (int ticksBefore = 1; ticksBefore <= 30; ticksBefore++) {
        recordRun(&before, ticksBefore, after, dt, ticks, outReinit, dbgReinit);
        EXPECT_EQ(0, memcmp(outFresh, outReinit, sizeof(outFresh))) << "outputs differ, ticks before re-init " << ticksBefore;
        EXPECT_EQ(0, memcmp(dbgFresh, dbgReinit, sizeof(dbgFresh))) << "FFT_FREQ differs, ticks before re-init " << ticksBefore;
    }
}

TEST(DynNotchRuntimeReinit, Standard_3k2_MaxHz450To600_SampleCountShrinks)
{
    // the bench case: sampleCount 3 -> 2
    expectReinitLikeFreshBoot(standardConfig(90, 450, 400, 3), standardConfig(90, 600, 400, 3), 1.0f / 3200.0f);
}

TEST(DynNotchRuntimeReinit, Standard_3k2_MaxHz600To450_SampleCountGrows)
{
    expectReinitLikeFreshBoot(standardConfig(90, 600, 400, 3), standardConfig(90, 450, 400, 3), 1.0f / 3200.0f);
}

TEST(DynNotchRuntimeReinit, Standard_8k_MaxHz300To600)
{
    // sampleCount 13 -> 6
    expectReinitLikeFreshBoot(standardConfig(100, 300, 300, 3), standardConfig(100, 600, 300, 3), 1.0f / 8000.0f);
}

TEST(DynNotchRuntimeReinit, Custom_3k2_ChangeGroups)
{
    expectReinitLikeFreshBoot(customConfig(3, 100, 200, 400, 4, 201, 450, 500),
                              customConfig(2, 100, 200, 400, 2, 201, 600, 500), 1.0f / 3200.0f);
}

TEST(DynNotchRuntimeReinit, StandardToCustomAndBack)
{
    const float dt = 1.0f / 3200.0f;
    expectReinitLikeFreshBoot(standardConfig(90, 450, 400, 3), customConfig(2, 100, 200, 400, 2, 201, 600, 500), dt);
    expectReinitLikeFreshBoot(customConfig(2, 100, 200, 400, 2, 201, 600, 500), standardConfig(90, 450, 400, 3), dt);
}

