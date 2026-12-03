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

#include "common/time.h"

// How long a bitbang output frame may run before it counts as stalled: twice
// the frame, so a frame that is merely late is left to finish. A frame is
// `slots` timer paced DMA beats at `slotRateHz` (DShot600: 51 at 1.8 MHz, so
// ~28 us and a ~56 us limit).
static inline timeDelta_t bbOutputFrameTimeoutUs(uint32_t slots, uint32_t slotRateHz)
{
    return (timeDelta_t)(slots * 1000000U / slotRateHz * 2);
}

// An output frame that was started but whose transfer complete interrupt has
// not arrived within the limit. Its stream will not finish by itself, so the
// next frame must reload it rather than enable it as it stands.
static inline bool bbOutputFrameStalled(bool outputPending, timeUs_t nowUs, timeUs_t sentUs, timeDelta_t timeoutUs)
{
    return outputPending && cmpTimeUs(nowUs, sentUs) > timeoutUs;
}

// A telemetry capture that started at `startCycles` (CPU cycle counter) and
// is still running. Until it is past its window plus margin, `timeoutCycles`,
// the ESC may be replying, and stopping it would drive the line push-pull
// against the ESC (#15533). Unsigned subtraction keeps the age right across
// the counter's wrap.
static inline bool bbCaptureTimedOut(uint32_t nowCycles, uint32_t startCycles, uint32_t timeoutCycles)
{
    return (uint32_t)(nowCycles - startCycles) > timeoutCycles;
}

// The state a port group's frame passes through, shared by the DMA ISR and the
// PID task. bbPort_t holds it in a union with the same fields unnamed, so the
// platform drivers still write bbPort->outputPending; the helpers below take
// the named struct, so the unit tests can drive them through the interrupt
// orderings.
typedef struct bbFrameState_s {
    // An output frame is running and its completion is still to come
    volatile bool outputPending;
    // A telemetry capture is running
    volatile bool telemetryPending;
    // The stream's registers must be reloaded before the next frame
    volatile bool reinitRequired;
    // The capture is not to be decoded
    bool telemetryAborted;
    // CPU cycle counter when the capture started
    volatile uint32_t inputStartCycles;
} bbFrameState_t;

// DMA ISR, at the transfer complete of an output frame. True if the frame was
// still pending, and so a capture of the ESC's reply starts. False for the
// completion raised by stopping a stream whose frame was given up: there is
// no reply to capture.
static inline bool bbOutputCompletionStartsCapture(bbFrameState_t *frame)
{
    if (!frame->outputPending) {
        return false;
    }
    frame->outputPending = false;
    return true;
}

// DMA ISR, once the port is an input: the capture starts. The start time is
// set before telemetryPending, so a reader that sees the capture also sees
// when it started.
static inline void bbCaptureStarted(bbFrameState_t *frame, uint32_t nowCycles)
{
    frame->inputStartCycles = nowCycles;
    frame->telemetryPending = true;
}

// DMA ISR, at the transfer complete of a capture.
static inline void bbCaptureCompleted(bbFrameState_t *frame)
{
    frame->telemetryPending = false;
}

// Give up an output frame whose completion did not come in time, with the ISR
// held off. Its completion, if it comes, then starts no capture, and the next
// frame reloads the stream. Its input buffer holds the capture before it,
// already decoded, so it is marked aborted and not decoded again.
static inline void bbGiveUpFrame(bbFrameState_t *frame)
{
    frame->outputPending = false;
    frame->reinitRequired = true;
    frame->telemetryAborted = true;
}

// bbDeferFrame(), when the line is still busy after the frame plus the capture
// backstop, with the ISR held off. Returns true to defer the update: a capture
// younger than its window may be receiving the ESC's reply, and stopping it
// would drive the line against the ESC. Otherwise settles every port and
// returns false: a capture still pending has timed out and is marked aborted;
// an output frame still pending is given up, so its completion, if it comes,
// starts no capture, and its stream is reloaded. Both are marked aborted, as
// their buffers hold a partial capture or one already decoded.
static inline bool bbSettleStalledPorts(bbFrameState_t *const frames[], int count, uint32_t nowCycles, uint32_t timeoutCycles)
{
    for (int i = 0; i < count; i++) {
        if (frames[i]->telemetryPending
            && !bbCaptureTimedOut(nowCycles, frames[i]->inputStartCycles, timeoutCycles)) {
            return true;
        }
    }

    for (int i = 0; i < count; i++) {
        bbFrameState_t *frame = frames[i];
        if (frame->outputPending) {
            bbGiveUpFrame(frame);
        }
        if (frame->telemetryPending) {
            frame->telemetryAborted = true;
        }
    }

    return false;
}
