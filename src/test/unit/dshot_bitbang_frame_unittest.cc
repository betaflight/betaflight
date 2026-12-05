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

#include <stdint.h>
#include <stdbool.h>

extern "C" {
#include "drivers/dshot_bitbang_frame.h"
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

// A frame is 16 bits of 3 states plus 3 hold states, paced at 3 states per bit
static const uint32_t frameSlots = 16 * 3 + 3;

static uint32_t slotRateHz(uint32_t dshotKbit)
{
    return dshotKbit * 1000 * 3;
}

TEST(DshotBitbangFrameUnittest, TimeoutIsTwiceTheFrame)
{
    // 51 slots at 1.8 MHz is 28.3 us
    EXPECT_EQ(56, bbOutputFrameTimeoutUs(frameSlots, slotRateHz(600)));
    EXPECT_EQ(112, bbOutputFrameTimeoutUs(frameSlots, slotRateHz(300)));
    EXPECT_EQ(226, bbOutputFrameTimeoutUs(frameSlots, slotRateHz(150)));
}

TEST(DshotBitbangFrameUnittest, TimeoutLeavesTheNextLoopRoomToFinishACapture)
{
    // A stalled frame must be caught at the next update, so the limit has to be
    // well inside the shortest loop the protocol is run at: 8 kHz for DShot600,
    // 4 kHz for DShot300.
    EXPECT_LT(bbOutputFrameTimeoutUs(frameSlots, slotRateHz(600)), 125);
    EXPECT_LT(bbOutputFrameTimeoutUs(frameSlots, slotRateHz(300)), 250);
}

TEST(DshotBitbangFrameUnittest, FrameThatCompletedIsNotStalled)
{
    const timeDelta_t timeoutUs = bbOutputFrameTimeoutUs(frameSlots, slotRateHz(600));

    // The ISR clears outputPending on completion, however long ago the frame went out
    EXPECT_FALSE(bbOutputFrameStalled(false, 1000000, 1000, timeoutUs));
}

TEST(DshotBitbangFrameUnittest, FrameStillInTimeIsNotStalled)
{
    const timeDelta_t timeoutUs = bbOutputFrameTimeoutUs(frameSlots, slotRateHz(600));
    const timeUs_t sentUs = 5000;

    EXPECT_FALSE(bbOutputFrameStalled(true, sentUs, sentUs, timeoutUs));
    EXPECT_FALSE(bbOutputFrameStalled(true, sentUs + 30, sentUs, timeoutUs));
    EXPECT_FALSE(bbOutputFrameStalled(true, sentUs + timeoutUs, sentUs, timeoutUs));
}

TEST(DshotBitbangFrameUnittest, FramePastTheLimitIsStalled)
{
    const timeDelta_t timeoutUs = bbOutputFrameTimeoutUs(frameSlots, slotRateHz(600));
    const timeUs_t sentUs = 5000;

    EXPECT_TRUE(bbOutputFrameStalled(true, sentUs + timeoutUs + 1, sentUs, timeoutUs));
    // One 8 kHz loop later, where bbUpdateComplete() next looks
    EXPECT_TRUE(bbOutputFrameStalled(true, sentUs + 125, sentUs, timeoutUs));
}

TEST(DshotBitbangFrameUnittest, StallIsDetectedAcrossMicrosWrap)
{
    const timeDelta_t timeoutUs = bbOutputFrameTimeoutUs(frameSlots, slotRateHz(600));
    const timeUs_t sentUs = UINT32_MAX - 20;

    EXPECT_FALSE(bbOutputFrameStalled(true, sentUs + 30, sentUs, timeoutUs));
    EXPECT_TRUE(bbOutputFrameStalled(true, sentUs + 125, sentUs, timeoutUs));
}

// The capture window at DShot600 with its 25% margin, ~78 us, in cycles of a
// 216 MHz F7
static const uint32_t captureTimeoutCycles = 78 * 216;

TEST(DshotBitbangFrameUnittest, CaptureThatJustStartedIsNotTimedOut)
{
    // A late output completion started it a moment ago: the ESC's reply is
    // still to come, so it must not be stopped
    const uint32_t startCycles = 1000000;

    EXPECT_FALSE(bbCaptureTimedOut(startCycles, startCycles, captureTimeoutCycles));
    EXPECT_FALSE(bbCaptureTimedOut(startCycles + 10 * 216, startCycles, captureTimeoutCycles));
    EXPECT_FALSE(bbCaptureTimedOut(startCycles + captureTimeoutCycles, startCycles, captureTimeoutCycles));
}

TEST(DshotBitbangFrameUnittest, CapturePastItsWindowIsTimedOut)
{
    const uint32_t startCycles = 1000000;

    EXPECT_TRUE(bbCaptureTimedOut(startCycles + captureTimeoutCycles + 1, startCycles, captureTimeoutCycles));
    // One 8 kHz loop later
    EXPECT_TRUE(bbCaptureTimedOut(startCycles + 125 * 216, startCycles, captureTimeoutCycles));
}

TEST(DshotBitbangFrameUnittest, CaptureAgeIsRightAcrossCycleCounterWrap)
{
    // The cycle counter wraps every ~20 s at 216 MHz
    const uint32_t startCycles = UINT32_MAX - 100;

    EXPECT_FALSE(bbCaptureTimedOut(startCycles + 10 * 216, startCycles, captureTimeoutCycles));
    EXPECT_TRUE(bbCaptureTimedOut(startCycles + 125 * 216, startCycles, captureTimeoutCycles));
}

// Interrupt timing on the stall path. Each test plays a port's frame state
// through the helpers that bbDMAIrqHandler() and bbDeferFrame() call, in the
// order the interrupt can land relative to the stall check.

// What bbDMAIrqHandler() does at an output frame's transfer complete: the
// capture starts only for a frame still pending. Returns whether it started.
static bool isrOutputComplete(bbFrameState_t *frame, uint32_t nowCycles)
{
    if (!bbOutputCompletionStartsCapture(frame)) {
        return false;
    }
    // bbSwitchToInput() runs here
    bbCaptureStarted(frame, nowCycles);
    return true;
}

static bbFrameState_t stalledOutput(void)
{
    bbFrameState_t frame = {};
    frame.outputPending = true;
    return frame;
}

TEST(DshotBitbangFrameUnittest, LateCompletionJustBeforeTheStallCheckDefers)
{
    bbFrameState_t port = stalledOutput();
    bbFrameState_t *frames[] = { &port };
    const uint32_t completionCycles = 5000000;

    // The output completion comes late, one microsecond before the check
    ASSERT_TRUE(isrOutputComplete(&port, completionCycles));

    // The capture is young: defer, and leave the port as an input, unmarked
    EXPECT_TRUE(bbSettleStalledPorts(frames, 1, completionCycles + 216, captureTimeoutCycles));
    EXPECT_TRUE(port.telemetryPending);
    EXPECT_FALSE(port.telemetryAborted);
    EXPECT_FALSE(port.reinitRequired);
    EXPECT_FALSE(port.outputPending);
}

TEST(DshotBitbangFrameUnittest, DeferredCaptureThatCompletesIsDecoded)
{
    bbFrameState_t port = stalledOutput();
    bbFrameState_t *frames[] = { &port };
    const uint32_t completionCycles = 5000000;

    ASSERT_TRUE(isrOutputComplete(&port, completionCycles));
    ASSERT_TRUE(bbSettleStalledPorts(frames, 1, completionCycles + 216, captureTimeoutCycles));

    // The ESC's reply arrives and the capture completes before the next update
    bbCaptureCompleted(&port);

    // The line is free, so the next update goes out and decodes this capture
    EXPECT_FALSE(port.telemetryPending);
    EXPECT_FALSE(port.outputPending);
    EXPECT_FALSE(port.telemetryAborted);
}

TEST(DshotBitbangFrameUnittest, DeferredCaptureThatNeverCompletesIsAbortedOnceTimedOut)
{
    bbFrameState_t port = stalledOutput();
    bbFrameState_t *frames[] = { &port };
    const uint32_t completionCycles = 5000000;

    ASSERT_TRUE(isrOutputComplete(&port, completionCycles));
    // Still inside its window at the next 8 kHz loop's check
    EXPECT_TRUE(bbSettleStalledPorts(frames, 1, completionCycles + 60 * 216, captureTimeoutCycles));

    // Past its window on the loop after: settled and not decoded
    EXPECT_FALSE(bbSettleStalledPorts(frames, 1, completionCycles + 185 * 216, captureTimeoutCycles));
    EXPECT_TRUE(port.telemetryAborted);
}

TEST(DshotBitbangFrameUnittest, CompletionAfterTheSettleStartsNoCapture)
{
    bbFrameState_t port = stalledOutput();
    bbFrameState_t *frames[] = { &port };
    const uint32_t checkCycles = 5000000;

    // No capture is running, so the stalled frame is given up
    EXPECT_FALSE(bbSettleStalledPorts(frames, 1, checkCycles, captureTimeoutCycles));
    EXPECT_FALSE(port.outputPending);
    EXPECT_TRUE(port.reinitRequired);
    EXPECT_TRUE(port.telemetryAborted);

    // Its completion comes after all, or is raised by stopping the stream:
    // no capture starts, so bbUpdateComplete() can reload the stream
    EXPECT_FALSE(isrOutputComplete(&port, checkCycles + 216));
    EXPECT_FALSE(port.telemetryPending);
}

TEST(DshotBitbangFrameUnittest, YoungCaptureOnOnePortDefersAllPorts)
{
    bbFrameState_t capturing = stalledOutput();
    bbFrameState_t stalled = stalledOutput();
    bbFrameState_t *frames[] = { &capturing, &stalled };
    const uint32_t completionCycles = 5000000;

    ASSERT_TRUE(isrOutputComplete(&capturing, completionCycles));

    // The update is deferred as a whole: the other port is left as it was,
    // to be settled when no capture is young
    EXPECT_TRUE(bbSettleStalledPorts(frames, 2, completionCycles + 216, captureTimeoutCycles));
    EXPECT_TRUE(stalled.outputPending);
    EXPECT_FALSE(stalled.reinitRequired);
    EXPECT_FALSE(stalled.telemetryAborted);
}

TEST(DshotBitbangFrameUnittest, TimedOutCaptureAndStalledFrameAreBothSettled)
{
    bbFrameState_t capturing = stalledOutput();
    bbFrameState_t stalled = stalledOutput();
    bbFrameState_t idle = {};
    bbFrameState_t *frames[] = { &capturing, &stalled, &idle };
    const uint32_t completionCycles = 5000000;

    ASSERT_TRUE(isrOutputComplete(&capturing, completionCycles));

    EXPECT_FALSE(bbSettleStalledPorts(frames, 3, completionCycles + 200 * 216, captureTimeoutCycles));
    // The timed out capture is not decoded
    EXPECT_TRUE(capturing.telemetryAborted);
    EXPECT_FALSE(capturing.reinitRequired);
    // The frame that never completed is given up and reloaded
    EXPECT_FALSE(stalled.outputPending);
    EXPECT_TRUE(stalled.reinitRequired);
    EXPECT_TRUE(stalled.telemetryAborted);
    // A port with nothing pending is left alone
    EXPECT_FALSE(idle.telemetryAborted);
    EXPECT_FALSE(idle.reinitRequired);
}

// What bbCheckLastFrame() does to a port in output direction: a frame whose
// completion did not come within the limit is given up.
static void checkLastFrame(bbFrameState_t *frame, timeUs_t nowUs, timeUs_t sentUs, timeDelta_t timeoutUs)
{
    if (bbOutputFrameStalled(frame->outputPending, nowUs, sentUs, timeoutUs)) {
        bbGiveUpFrame(frame);
    }
}

TEST(DshotBitbangFrameUnittest, GivenUpFrameIsNotDecodedAgain)
{
    bbFrameState_t port = stalledOutput();

    bbGiveUpFrame(&port);

    EXPECT_FALSE(port.outputPending);
    EXPECT_TRUE(port.reinitRequired);
    // Its buffer holds the capture before it, already decoded
    EXPECT_TRUE(port.telemetryAborted);
}

TEST(DshotBitbangFrameUnittest, StalledPortGivenUpDuringADeferralIsNotDecodedAgain)
{
    // Port A captures a late reply; port B's frame never completes
    bbFrameState_t a = stalledOutput();
    bbFrameState_t b = stalledOutput();
    bbFrameState_t *frames[] = { &a, &b };
    const timeDelta_t timeoutUs = bbOutputFrameTimeoutUs(frameSlots, slotRateHz(600));
    const timeUs_t sentUs = 10000;
    const uint32_t completionCycles = 5000000;

    ASSERT_TRUE(isrOutputComplete(&a, completionCycles));

    // A's young capture defers the update
    ASSERT_TRUE(bbSettleStalledPorts(frames, 2, completionCycles + 216, captureTimeoutCycles));

    // bbUpdateComplete() still runs bbCheckLastFrame(), which gives up B
    checkLastFrame(&b, sentUs + 110, sentUs, timeoutUs);
    EXPECT_FALSE(b.outputPending);
    EXPECT_TRUE(b.reinitRequired);

    // A's capture completes, so the line is free and the next update goes out
    bbCaptureCompleted(&a);
    EXPECT_FALSE(a.telemetryPending || a.outputPending || b.telemetryPending || b.outputPending);

    // It decodes A's capture but not B's old one
    EXPECT_FALSE(a.telemetryAborted);
    EXPECT_TRUE(b.telemetryAborted);
}
