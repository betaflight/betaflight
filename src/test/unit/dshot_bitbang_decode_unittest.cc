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

// decode_bb(): the bitbang DShot telemetry decoder.
//
// Two kinds of test. Known answers: a telemetry value is encoded the way an
// ESC sends it, sampled at 3x, and must decode to the same value. Reference:
// the decoder must return what the edge-by-edge decoder it replaced returns,
// for good frames, damaged frames and noise. That decoder is kept below as
// referenceDecode(), with its own copy of the preamble skip state.
//
// Time stays below the 32 bit wrap of micros() here.

#include <stdint.h>
#include <string.h>

extern "C" {
#include "platform.h"

#include "common/maths.h"
#include "common/time.h"
#include "drivers/dshot.h"
#include "drivers/dshot_bitbang_decode.h"
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

namespace {

// As the driver captures it: DSHOT_BB_PORT_IP_BUF_LENGTH samples per port.
const uint32_t sampleCount = 140;

// Both decoders can load a few samples past `count` before they see that the
// window has ended. They must not use them, see ResultDoesNotDependOnSamplesPastTheEnd.
const uint32_t samplePad = 8;

const uint32_t minValidSamples = (21 - 2) * 3;
const uint32_t maxValidSamples = (21 + 2) * 3;
const timeDelta_t marginCheckIntervalUs = 500000;
const uint32_t telemetryStartMargin = 5;

uint32_t rngState;

uint32_t rng(void)
{
    // xorshift32
    rngState ^= rngState << 13;
    rngState ^= rngState >> 17;
    rngState ^= rngState << 5;
    return rngState;
}

uint32_t refMinMargin = UINT32_MAX;
timeUs_t refNextMarginCheckUs;
uint8_t refPreambleSkip;

uint32_t referenceDecodeValue(uint32_t value)
{
    const uint32_t iv = 0xffffffff;
    static const uint32_t decode[32] = {
        iv, iv, iv, iv, iv, iv, iv, iv, iv, 9, 10, 11, iv, 13, 14, 15,
        iv, iv, 2, 3, iv, 5, 6, 7, iv, 0, 8, 1, iv, 4, 12, iv };

    value &= 0xfffff;

    uint32_t decodedValue = decode[value & 0x1f];
    decodedValue |= decode[(value >> 5) & 0x1f] << 4;
    decodedValue |= decode[(value >> 10) & 0x1f] << 8;
    decodedValue |= decode[(value >> 15) & 0x1f] << 12;

    uint32_t csum = decodedValue;
    csum = csum ^ (csum >> 8);
    csum = csum ^ (csum >> 4);

    if ((csum & 0xf) != 0xf || decodedValue > 0xffff) {
        return DSHOT_TELEMETRY_INVALID;
    }
    return decodedValue >> 4;
}

// The decoder before the two-samples-per-load edge scan: one sample at a time,
// four to a loop pass. Kept line for line so that it stays a fixed reference.
uint32_t referenceDecode(uint16_t buffer[], uint32_t count, uint32_t bit, timeUs_t now)
{
    uint32_t mask = 1 << bit;
    uint16_t lastValue = 0;
    uint32_t value = 0;

    uint16_t* p = buffer;
    uint16_t* endP = p + count - minValidSamples;

    p += refPreambleSkip;

    while (p < endP) {
        if (!(*p++ & mask) ||
            !(*p++ & mask) ||
            !(*p++ & mask) ||
            !(*p++ & mask)) {
            break;
        }
    }

    const uint32_t startMargin = p - buffer;

    if (p >= endP) {
        if (refPreambleSkip > 0) {
            refPreambleSkip--;
        }
        return DSHOT_TELEMETRY_NOEDGE;
    }

    const int remaining = MIN(count - startMargin, maxValidSamples);
    uint16_t* oldP = p;
    uint32_t bits = 0;
    endP = p + remaining;

    while (endP > p) {
        if ((*p++ & mask) != lastValue ||
            (*p++ & mask) != lastValue ||
            (*p++ & mask) != lastValue ||
            (*p++ & mask) != lastValue) {
            if (endP > p) {
                const int len = MAX((p - oldP + 1) / 3, 1);
                bits += len;
                value <<= len;
                value |= 1 << (len - 1);
                oldP = p;
                lastValue = *(p - 1) & mask;
            }
        }
    }

    if (bits < 18) {
        return DSHOT_TELEMETRY_NOEDGE;
    }

    const int nlen = 21 - bits;
    if (nlen < 0) {
        return DSHOT_TELEMETRY_NOEDGE;
    }

    if (startMargin < refMinMargin) {
        refMinMargin = startMargin;
    }

    if (cmpTimeUs(now, refNextMarginCheckUs) >= 0) {
        refNextMarginCheckUs += marginCheckIntervalUs;

        if (refNextMarginCheckUs < now) {
            refNextMarginCheckUs = now + telemetryStartMargin;
        }

        if (refMinMargin > telemetryStartMargin) {
            refPreambleSkip = refMinMargin - telemetryStartMargin;
        } else {
            refPreambleSkip = 0;
        }

        refMinMargin = UINT32_MAX;
    }

    if (nlen > 0) {
        value <<= nlen;
        value |= 1 << (nlen - 1);
    }

    return referenceDecodeValue(value);
}

// The 21 bit word an ESC sends for a 12 bit telemetry value: a start bit and
// four GCR quintets (three data nibbles and a checksum nibble). A 1 is a
// change of line level at the start of that bit, a 0 is no change.
uint32_t telemetryWord(uint16_t value12)
{
    static const uint8_t gcr[16] = {
        0x19, 0x1b, 0x12, 0x13, 0x1d, 0x15, 0x16, 0x17,
        0x1a, 0x09, 0x0a, 0x0b, 0x1e, 0x0d, 0x0e, 0x0f };

    const uint32_t n2 = (value12 >> 8) & 0xf;
    const uint32_t n1 = (value12 >> 4) & 0xf;
    const uint32_t n0 = value12 & 0xf;
    const uint32_t csum = ~(n2 ^ n1 ^ n0) & 0xf;

    return (1u << 20) | (gcr[n2] << 15) | (gcr[n1] << 10) | (gcr[n0] << 5) | gcr[csum];
}

// Sample the word on line `bit` of the port, the other lines left as they are.
// The line idles high for `margin` samples. Each bit lasts three samples, and
// `jitter` moves each edge by up to one sample either way.
void writeFrame(uint16_t *buffer, uint32_t count, uint32_t bit, uint32_t word, uint32_t margin, bool jitter)
{
    const uint16_t mask = 1 << bit;
    for (uint32_t i = 0; i < count; i++) {
        buffer[i] |= mask;
    }

    // Level changes, as sample offsets from the end of the margin
    uint32_t edges[22];
    int edgeCount = 0;
    for (int i = 0; i < 21; i++) {
        if (word & (1u << (20 - i))) {
            edges[edgeCount++] = i * 3;
        }
    }
    // The line goes back to idle after the last bit
    if (edgeCount & 1) {
        edges[edgeCount++] = 21 * 3;
    }

    if (jitter) {
        // Each edge is at most one sample early or late, and a run of n bits
        // stays 3n - 1 to 3n + 1 samples long, which is what 3x sampling can
        // tell apart. The first edge sets the margin and does not move.
        int shift = 0;
        for (int i = 1; i < edgeCount; i++) {
            shift = constrain(shift + (int)(rng() % 3) - 1, -1, 1);
            edges[i] += shift;
        }
    }

    bool low = false;
    int next = 0;
    for (uint32_t i = 0; margin + i < count; i++) {
        while (next < edgeCount && edges[next] == i) {
            low = !low;
            next++;
        }
        if (low) {
            buffer[margin + i] &= ~mask;
        }
    }
}

void fillRandom(uint16_t *buffer, uint32_t count)
{
    for (uint32_t i = 0; i < count; i++) {
        buffer[i] = rng();
    }
}

class DshotBitbangDecode : public ::testing::Test {
protected:
    uint16_t buffer[sampleCount + samplePad];
    uint16_t copy[sampleCount + samplePad];

    void SetUp() override
    {
        rngState = 0x2545f491;
    }

    // decode_bb() keeps its preamble skip state between calls, and so between
    // tests. The reference has the same state, so every call in this file goes
    // through here: both decoders see every buffer, at the same time, and stay
    // in step. Returns what decode_bb() returned.
    uint32_t decode(uint32_t bit)
    {
        memcpy(copy, buffer, sizeof(buffer));
        // The reference gets the opposite samples past the end
        for (uint32_t pad = 0; pad < samplePad; pad++) {
            copy[sampleCount + pad] = ~buffer[sampleCount + pad];
        }
        const uint32_t expected = referenceDecode(copy, sampleCount, bit, nowUs);
        const uint32_t actual = decode_bb(buffer, sampleCount, bit, nowUs);
        EXPECT_EQ(expected, actual) << "bit " << bit << " now " << nowUs;
        return actual;
    }

    // The decoders skip the samples they expect ahead of the frame, from the
    // margins of the frames seen before the last margin check. A line with no
    // edge takes one sample off the skip, so this takes it back to zero.
    // A line with no edge does not run the margin check, so one that is due
    // (at time zero, when the test runs alone) would set the skip from the
    // next frame. A frame with a margin of one runs any due check and leaves
    // the skip at zero.
    void clearPreambleSkip(void)
    {
        memset(buffer, 0xff, sizeof(buffer));
        for (int i = 0; i < 256; i++) {
            decode(0);
        }
        memset(buffer, 0, sizeof(buffer));
        writeFrame(buffer, sampleCount, 0, telemetryWord(0), 1, false);
        EXPECT_EQ(0u, decode(0));
    }

    // Time only moves forward, as micros() does
    static timeUs_t nowUs;

    void advance(timeDelta_t us)
    {
        nowUs += us;
    }
};

timeUs_t DshotBitbangDecode::nowUs = 0;

} // namespace

TEST_F(DshotBitbangDecode, DecodesEveryTelemetryValue)
{
    for (uint32_t value = 0; value < 4096; value++) {
        memset(buffer, 0, sizeof(buffer));
        writeFrame(buffer, sampleCount, 3, telemetryWord(value), 20, false);
        ASSERT_EQ(value, decode(3)) << "value " << value;
    }
}

TEST_F(DshotBitbangDecode, DecodesOnEveryPinWithJitterAndAnyMargin)
{
    // No margin check comes due in this test, as time does not move
    clearPreambleSkip();

    for (int i = 0; i < 20000; i++) {
        const uint32_t value = rng() & 0xfff;
        const uint32_t bit = rng() % 16;
        const uint32_t margin = 1 + rng() % 60;

        // The other 15 lines of the port carry noise
        fillRandom(buffer, sampleCount + samplePad);
        writeFrame(buffer, sampleCount, bit, telemetryWord(value), margin, true);
        ASSERT_EQ(value, decode(bit)) << "value " << value << " bit " << bit << " margin " << margin;
    }
}

TEST_F(DshotBitbangDecode, LineThatStaysHighHasNoEdge)
{
    memset(buffer, 0xff, sizeof(buffer));
    EXPECT_EQ((uint32_t)DSHOT_TELEMETRY_NOEDGE, decode(7));
}

TEST_F(DshotBitbangDecode, BadChecksumIsInvalid)
{
    // One data nibble changed, checksum left as it was
    const uint32_t word = telemetryWord(0x123) ^ (0x19 ^ 0x1b);

    memset(buffer, 0, sizeof(buffer));
    writeFrame(buffer, sampleCount, 0, word, 20, false);
    EXPECT_EQ((uint32_t)DSHOT_TELEMETRY_INVALID, decode(0));
}

TEST_F(DshotBitbangDecode, SameAsReferenceOnGoodFrames)
{
    for (int i = 0; i < 100000; i++) {
        const uint32_t bit = rng() % 16;

        fillRandom(buffer, sampleCount + samplePad);
        writeFrame(buffer, sampleCount, bit, telemetryWord(rng() & 0xfff), 1 + rng() % 90, (rng() & 1) != 0);
        decode(bit);
        ASSERT_FALSE(HasFailure());

        // Let the margin check come due now and then, so the preamble skip moves
        if ((i & 0x3ff) == 0) {
            advance(marginCheckIntervalUs / 3);
        }
    }
}

TEST_F(DshotBitbangDecode, SameAsReferenceOnDamagedFrames)
{
    for (int i = 0; i < 100000; i++) {
        const uint32_t bit = rng() % 16;

        fillRandom(buffer, sampleCount + samplePad);
        writeFrame(buffer, sampleCount, bit, telemetryWord(rng() & 0xfff), 1 + rng() % 90, true);
        // Flip up to four samples on the line
        for (uint32_t flips = rng() % 5; flips > 0; flips--) {
            buffer[rng() % sampleCount] ^= 1 << bit;
        }
        decode(bit);
        ASSERT_FALSE(HasFailure());

        if ((i & 0x3ff) == 0) {
            advance(marginCheckIntervalUs / 3);
        }
    }
}

TEST_F(DshotBitbangDecode, SameAsReferenceOnNoise)
{
    for (int i = 0; i < 100000; i++) {
        const uint32_t bit = rng() % 16;
        const uint16_t mask = 1 << bit;

        fillRandom(buffer, sampleCount + samplePad);
        if (i & 1) {
            // Runs of one to twelve samples, the lengths a frame is made of
            bool high = true;
            for (uint32_t pos = 0; pos < sampleCount;) {
                for (uint32_t run = 1 + rng() % 12; run > 0 && pos < sampleCount; run--, pos++) {
                    buffer[pos] = high ? (buffer[pos] | mask) : (buffer[pos] & ~mask);
                }
                high = !high;
            }
        }
        decode(bit);
        ASSERT_FALSE(HasFailure());

        if ((i & 0x3ff) == 0) {
            advance(marginCheckIntervalUs / 3);
        }
    }
}

TEST_F(DshotBitbangDecode, ResultDoesNotDependOnSamplesPastTheEnd)
{
    for (int i = 0; i < 50000; i++) {
        const uint32_t bit = rng() % 16;

        // A frame that starts late, so the decode window runs to the last sample
        fillRandom(buffer, sampleCount + samplePad);
        writeFrame(buffer, sampleCount, bit, telemetryWord(rng() & 0xfff), 60 + rng() % 30, true);

        // decode() gives the reference the same samples with the opposite
        // padding. Then decode_bb() again with that padding: the same answer.
        const uint32_t first = decode(bit);
        ASSERT_FALSE(HasFailure());
        for (uint32_t pad = 0; pad < samplePad; pad++) {
            buffer[sampleCount + pad] = ~buffer[sampleCount + pad];
        }
        ASSERT_EQ(first, decode(bit)) << "bit " << bit;
        ASSERT_FALSE(HasFailure());
    }
}
