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

#include <stdint.h>

extern "C" {

#include "platform.h"
#include "build/atomic.h"
#include "drivers/io.h"
#include "drivers/nvic.h"
#include "drivers/time.h"
#include "drivers/hx711.h"
#include "pg/hx711.h"

}

#include "gtest/gtest.h"

// Pulse and data-bit counts are part of the HX711 channel A/gain 128 protocol.
static constexpr unsigned HX711_TEST_DATA_BITS = 24;
static constexpr unsigned HX711_TEST_PULSES = 25;

extern "C" {

hx711Config_t hx711Config_System = {};
hx711Config_t hx711Config_Copy = {};

static uint32_t now;
static uint32_t bits;
static unsigned pulses;
static unsigned reads;
static unsigned owners[3];
static bool ready;
static bool high;
static bool stuckLow;
static uint8_t idleBasepri;
static uint8_t pulseBasepri;

static unsigned ioIndex(IO_t io)
{
    return static_cast<unsigned>(reinterpret_cast<uintptr_t>(io));
}

uint32_t millis(void)
{
    return now;
}

uint32_t micros(void)
{
    return now * 1000;
}

void delayMicroseconds(timeUs_t us)
{
    EXPECT_EQ(1u, us);
    EXPECT_EQ(high ? pulseBasepri : idleBasepri, atomic_BASEPRI);
}

IO_t IOGetByTag(ioTag_t tag)
{
    return tag ? reinterpret_cast<IO_t>(static_cast<uintptr_t>(tag)) : nullptr;
}

bool IOIsFreeOrPreinit(IO_t io)
{
    return !owners[ioIndex(io)];
}

void IOInit(IO_t io, resourceOwner_e owner, uint8_t index)
{
    (void)index;
    owners[ioIndex(io)] = static_cast<unsigned>(owner);
}

void IOConfigGPIO(IO_t io, ioConfig_t cfg)
{
    (void)io;
    (void)cfg;
}

void IOHi(IO_t io)
{
    EXPECT_EQ(1u, ioIndex(io));
    EXPECT_EQ(pulseBasepri, atomic_BASEPRI);
    high = true;
    pulses++;
}

void IOLo(IO_t io)
{
    EXPECT_EQ(1u, ioIndex(io));
    high = false;
    if (pulses == HX711_TEST_PULSES) {
        ready = false;
    }
}

bool IORead(IO_t io)
{
    EXPECT_EQ(2u, ioIndex(io));
    if (stuckLow) {
        return false;
    }
    if (!high) {
        return !ready;
    }
    EXPECT_EQ(pulseBasepri, atomic_BASEPRI);
    EXPECT_LT(reads, HX711_TEST_DATA_BITS);
    return !!(bits & (1u << (HX711_TEST_DATA_BITS - 1 - reads++)));
}

}

class Hx711Test : public ::testing::Test
{
protected:
    void SetUp() override
    {
        now = 0;
        bits = 0;
        pulses = 0;
        reads = 0;
        ready = false;
        high = false;
        stuckLow = false;
        atomic_BASEPRI = 0;
        idleBasepri = 0;
        pulseBasepri = NVIC_PRIO_MAX;
        for (unsigned &owner : owners) {
            owner = 0;
        }
        hx711Config_System.sckTag = 1;
        hx711Config_System.doutTag = 2;
    }

    static hx711Sample_t sample()
    {
        hx711Sample_t value;
        hx711GetSample(&value);
        return value;
    }

    // Deliver one conversion and verify the bit-bang contract: exactly 25
    // pulses, 24 data reads, SCK low afterwards and BASEPRI restored.
    static void feed(int32_t value)
    {
        bits = static_cast<uint32_t>(value) & 0xffffff;
        ready = true;
        pulses = 0;
        reads = 0;
        hx711Update();
        EXPECT_EQ(HX711_TEST_PULSES, pulses);
        EXPECT_EQ(HX711_TEST_DATA_BITS, reads);
        EXPECT_FALSE(high);
        EXPECT_EQ(idleBasepri, atomic_BASEPRI);
        EXPECT_EQ(value, sample().raw);
    }
};

TEST_F(Hx711Test, RefusesUnsetPins)
{
    hx711Config_System.sckTag = 0;
    hx711Config_System.doutTag = 0;
    hx711Init();
    EXPECT_FALSE(hx711IsConfigured());
    EXPECT_EQ(0u, sample().flags & HX711_CONFIGURED);
}

TEST_F(Hx711Test, RefusesIdenticalPins)
{
    hx711Config_System.doutTag = hx711Config_System.sckTag;
    hx711Init();
    EXPECT_FALSE(hx711IsConfigured());
}

TEST_F(Hx711Test, RefusesOwnedSck)
{
    owners[1] = 99;
    hx711Init();
    EXPECT_FALSE(hx711IsConfigured());
}

TEST_F(Hx711Test, RefusesOwnedDout)
{
    owners[2] = 99;
    hx711Init();
    EXPECT_FALSE(hx711IsConfigured());
}

TEST_F(Hx711Test, ConfiguresPinsAndReportsNoSampleYet)
{
    hx711Init();
    EXPECT_TRUE(hx711IsConfigured());
    EXPECT_EQ(HX711_CONFIGURED, sample().flags);
    EXPECT_EQ(UINT32_MAX, sample().ageMs);

    // No conversion pending: nothing is clocked.
    hx711Update();
    EXPECT_EQ(0u, pulses);
}

TEST_F(Hx711Test, ReinitClearsPreviousSample)
{
    hx711Init();
    feed(1234);
    EXPECT_EQ(1u, sample().sequence);

    // Init claims both pins, so a re-init must release them first.
    owners[1] = 0;
    owners[2] = 0;
    hx711Init();
    EXPECT_TRUE(hx711IsConfigured());
    EXPECT_EQ(0u, sample().sequence);
    EXPECT_EQ(0, sample().raw);
    EXPECT_EQ(UINT32_MAX, sample().ageMs);
}

TEST_F(Hx711Test, ClocksOnlyCompletedConversions)
{
    hx711Init();

    // DOUT still high means the conversion is not ready.
    ready = false;
    hx711Update();
    EXPECT_EQ(0u, pulses);

    now = 100;
    feed(0);
    EXPECT_EQ(1u, sample().sequence);
    EXPECT_EQ(100000u, sample().timeUs);
}

TEST_F(Hx711Test, SignExtendsTwentyFourBits)
{
    hx711Init();

    feed(8388607);
    EXPECT_EQ(8388607, sample().raw);

    feed(-8388608);
    EXPECT_EQ(-8388608, sample().raw);

    feed(-1);
    EXPECT_EQ(-1, sample().raw);

    feed(-42010);
    EXPECT_EQ(-42010, sample().raw);
}

TEST_F(Hx711Test, RejectsStuckLowDataLine)
{
    hx711Init();
    feed(-42000);
    const uint32_t goodSequence = sample().sequence;
    const uint32_t goodTime = sample().timeUs;

    // DOUT shorted low: the frame is clocked but must not be accepted.
    stuckLow = true;
    ready = true;
    pulses = 0;
    reads = 0;
    hx711Update();
    stuckLow = false;

    EXPECT_EQ(HX711_TEST_PULSES, pulses);
    EXPECT_EQ(0u, reads);
    EXPECT_EQ(goodSequence, sample().sequence);
    EXPECT_EQ(goodTime, sample().timeUs);
    EXPECT_EQ(-42000, sample().raw);
}

TEST_F(Hx711Test, SampleAgeAdvancesAcrossMillisWrap)
{
    hx711Init();
    now = 100;
    feed(-42000);

    EXPECT_EQ(0u, sample().ageMs);
    now += 249;
    EXPECT_EQ(249u, sample().ageMs);

    // Age is unsigned subtraction, so it survives a millis() wrap.
    now = UINT32_MAX - 100;
    feed(10);
    now = 149;
    EXPECT_EQ(250u, sample().ageMs);
}

TEST_F(Hx711Test, RestoresBasepriAfterEachPulse)
{
    hx711Init();

    // Unlocked before the pulse: ATOMIC_BLOCK raises BASEPRI for the pulse.
    atomic_BASEPRI = 0;
    idleBasepri = 0;
    pulseBasepri = NVIC_PRIO_MAX;
    feed(42);
    EXPECT_EQ(0, atomic_BASEPRI);

    // Already elevated above the block priority: unchanged and not lowered.
    atomic_BASEPRI = 5;
    idleBasepri = 5;
    pulseBasepri = 5;
    feed(43);
    EXPECT_EQ(5, atomic_BASEPRI);

    // Elevated below the block priority: raised for the pulse, then restored.
    atomic_BASEPRI = 200;
    idleBasepri = 200;
    pulseBasepri = NVIC_PRIO_MAX;
    feed(44);
    EXPECT_EQ(200, atomic_BASEPRI);
}
