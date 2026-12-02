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

#include <stdbool.h>
#include <stdint.h>

#define SITL_RATE_WARMUP_SECONDS 0.1
#define SITL_RATE_WINDOW_SECONDS 0.025
#define SITL_RATE_FILTER_WEIGHT 0.1
#define SITL_PAUSE_SECONDS 0.1

typedef struct sitlRateEstimator_s {
    double simulatedInterval;
    double realInterval;
    double warmupSimulatedTime;
    double warmupRealTime;
    double windowSimulatedTime;
    double windowRealTime;
    double stillRealTime;
    unsigned warmupSamples;
    bool initialized;
} sitlRateEstimator_t;

static inline void sitlRateEstimatorReset(sitlRateEstimator_t *estimator)
{
    estimator->simulatedInterval = 0.0;
    estimator->realInterval = 0.0;
    estimator->warmupSimulatedTime = 0.0;
    estimator->warmupRealTime = 0.0;
    estimator->windowSimulatedTime = 0.0;
    estimator->windowRealTime = 0.0;
    estimator->stillRealTime = 0.0;
    estimator->warmupSamples = 0;
    estimator->initialized = false;
}

static inline bool sitlRateEstimatorUpdate(sitlRateEstimator_t *estimator, double deltaSim, double deltaReal, double *rate)
{
    // Exclude slow simulator intervals without discarding warm-up progress.
    if (deltaSim < 0.0 || deltaSim >= 0.02 || deltaReal < 0.0) {
        estimator->stillRealTime = 0.0;
        return false;
    }

    // A repeated timestamp keeps its real time for the next step, a pause does not
    if (deltaSim == 0.0) {
        estimator->stillRealTime += deltaReal;
        return false;
    }
    if (estimator->stillRealTime < SITL_PAUSE_SECONDS) {
        deltaReal += estimator->stillRealTime;
    }
    estimator->stillRealTime = 0.0;

    // Whole windows, so packets in bursts count as much as evenly spaced ones
    estimator->windowSimulatedTime += deltaSim;
    estimator->windowRealTime += deltaReal;
    if (estimator->windowRealTime + 1e-12 < SITL_RATE_WINDOW_SECONDS) {
        return false;
    }
    deltaSim = estimator->windowSimulatedTime;
    deltaReal = estimator->windowRealTime;
    estimator->windowSimulatedTime = 0.0;
    estimator->windowRealTime = 0.0;

    if (!estimator->initialized) {
        // Start from an interval average so an early packet burst cannot set an
        // extreme rate before the filter has a representative real-time span.
        estimator->warmupSimulatedTime += deltaSim;
        estimator->warmupRealTime += deltaReal;
        estimator->warmupSamples++;

        if (estimator->warmupRealTime + 1e-12 < SITL_RATE_WARMUP_SECONDS) {
            return false;
        }

        estimator->simulatedInterval = estimator->warmupSimulatedTime / estimator->warmupSamples;
        estimator->realInterval = estimator->warmupRealTime / estimator->warmupSamples;
        estimator->initialized = true;
    } else {
        // Filter both intervals before division. Filtering their ratio would
        // still let one near-zero real interval create an unbounded sample.
        estimator->simulatedInterval += (deltaSim - estimator->simulatedInterval) * SITL_RATE_FILTER_WEIGHT;
        estimator->realInterval += (deltaReal - estimator->realInterval) * SITL_RATE_FILTER_WEIGHT;
    }

    if (estimator->realInterval <= 0.0) {
        return false;
    }

    *rate = estimator->simulatedInterval / estimator->realInterval;
    return true;
}

typedef struct sitlPause_s {
    double stillRealTime;
    bool paused;
} sitlPause_t;

// Paused: the timestamp did not change for SITL_PAUSE_SECONDS. Returns true when the state changes
static inline bool sitlPauseUpdate(sitlPause_t *pause, double deltaSim, double deltaReal)
{
    const bool wasPaused = pause->paused;

    if (deltaSim < 0.0) {
        return false;  // the simulator restarted: not a pause
    }
    if (deltaSim > 0.0) {
        pause->stillRealTime = 0.0;
        pause->paused = false;
    } else {
        pause->stillRealTime += deltaReal;
        pause->paused = pause->stillRealTime >= SITL_PAUSE_SECONDS;
    }

    return pause->paused != wasPaused;
}

// Returns true when there was a pause to end
static inline bool sitlPauseEnd(sitlPause_t *pause)
{
    const bool wasPaused = pause->paused;

    pause->paused = false;
    pause->stillRealTime = 0.0;

    return wasPaused;
}

typedef struct sitlClock_s {
    uint64_t realNs;  // real time of the last update
    uint64_t simNs;
} sitlClock_t;

// Runs the clock to realNs at *rate, frozen while paused. A paused simulator that sends nothing until resumeNs
// has quit: the clock runs again at real time from resumeNs. Returns true when that ends the pause
static inline bool sitlClockUpdate(sitlClock_t *clock, sitlPause_t *pause, double *rate, uint64_t realNs, uint64_t resumeNs)
{
    bool resumed = false;

    if (pause->paused && realNs > resumeNs) {
        if (clock->realNs < resumeNs) {
            clock->realNs = resumeNs;
        }
        resumed = sitlPauseEnd(pause);
        *rate = 1.0;
    }
    if (realNs > clock->realNs) {
        if (!pause->paused) {
            clock->simNs += (uint64_t)((realNs - clock->realNs) * *rate);
        }
        clock->realNs = realNs;
    }

    return resumed;
}
