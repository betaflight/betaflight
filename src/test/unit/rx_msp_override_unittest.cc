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
#include <string.h>

extern "C" {
    #include "platform.h"

    #include "fc/rc_modes.h"
    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "pg/rx.h"
    #include "rx/rx.h"
    #include "rx/msp.h"
    #include "rx/msp_override.h"

    PG_REGISTER_ARRAY(modeActivationCondition_t, MAX_MODE_ACTIVATION_CONDITION_COUNT, modeActivationConditions, PG_MODE_ACTIVATION_PROFILE, 0);
}

#include "gtest/gtest.h"

static uint32_t simulationMillis = 0;

extern "C" {
    uint32_t millis(void) { return simulationMillis; }
    uint32_t micros(void) { return simulationMillis * 1000; }
    bool IS_RC_MODE_ACTIVE(boxId_e) { return false; }
}

// rxMspIsRcChannelFresh returns true only when the most recent MSP_SET_RAW_RC
// frame both (a) included the requested channel and (b) arrived within the
// freshness window. Without these guards an empty or short MSP frame would
// allow rxMspOverrideReadRawRc() to clamp masked channels to rx_min_usec.
TEST(MspOverrideTest, ChannelFreshness)
{
    // Before any frame is received, every channel is stale.
    simulationMillis = 1000;
    EXPECT_FALSE(rxMspIsRcChannelFresh(0));
    EXPECT_FALSE(rxMspIsRcChannelFresh(3));
    EXPECT_FALSE(rxMspIsRcChannelFresh(8));

    // A 4-channel (AETR-only) frame makes channels 0..3 fresh; AUX channels
    // beyond the frame's channelCount remain stale even though the frame
    // itself is current.
    uint16_t frame4[MAX_SUPPORTED_RC_CHANNEL_COUNT] = {1500, 1500, 1500, 1000};
    rxMspFrameReceive(frame4, 4);
    EXPECT_TRUE(rxMspIsRcChannelFresh(0));
    EXPECT_TRUE(rxMspIsRcChannelFresh(3));
    EXPECT_FALSE(rxMspIsRcChannelFresh(4));
    EXPECT_FALSE(rxMspIsRcChannelFresh(8));

    // Inside the freshness window: still fresh.
    simulationMillis = 1000 + 250;
    EXPECT_TRUE(rxMspIsRcChannelFresh(0));
    EXPECT_FALSE(rxMspIsRcChannelFresh(4));

    // A 6-channel frame extends freshness to AUX2 (channel 5).
    simulationMillis = 1500;
    uint16_t frame6[MAX_SUPPORTED_RC_CHANNEL_COUNT] = {1500, 1500, 1500, 1000, 2000, 1750};
    rxMspFrameReceive(frame6, 6);
    EXPECT_TRUE(rxMspIsRcChannelFresh(0));
    EXPECT_TRUE(rxMspIsRcChannelFresh(5));
    EXPECT_FALSE(rxMspIsRcChannelFresh(6));

    // Past the freshness window every channel becomes stale, regardless of
    // whether earlier frames had covered it.
    simulationMillis = 1500 + 301;
    EXPECT_FALSE(rxMspIsRcChannelFresh(0));
    EXPECT_FALSE(rxMspIsRcChannelFresh(5));

    // A subsequent shorter frame shrinks coverage: a previously-fresh AUX
    // channel must drop back to stale even while channels 0..3 stay fresh.
    simulationMillis = 2000;
    rxMspFrameReceive(frame4, 4);
    EXPECT_TRUE(rxMspIsRcChannelFresh(3));
    EXPECT_FALSE(rxMspIsRcChannelFresh(5));
}

class MspOverrideSwitchTest : public ::testing::Test
{
protected:
    rxConfig_t rxConfig = {};

    void SetUp() override
    {
        memset(modeActivationConditionsMutable(0), 0, sizeof(modeActivationCondition_t) * MAX_MODE_ACTIVATION_CONDITION_COUNT);
        setMap({ 0, 1, 3, 2, 4, 5, 6, 7 }); // AETR1234
    }

    // Radio channel of each function, in the order AERT1234
    void setMap(const uint8_t (&rcmap)[RX_MAPPABLE_CHANNEL_COUNT])
    {
        memcpy(rxConfig.rcmap, rcmap, sizeof(rxConfig.rcmap));
    }

    void setCondition(int index, boxId_e modeId, uint8_t auxChannelIndex, boxId_e linkedTo = BOXARM)
    {
        modeActivationCondition_t *mac = modeActivationConditionsMutable(index);
        mac->modeId = modeId;
        mac->auxChannelIndex = auxChannelIndex;
        mac->range.startStep = CHANNEL_VALUE_TO_STEP(1700);
        mac->range.endStep = CHANNEL_VALUE_TO_STEP(2100);
        mac->linkedTo = linkedTo;
    }
};

TEST_F(MspOverrideSwitchTest, NoOverrideSwitch)
{
    setCondition(0, BOXANGLE, 1);
    EXPECT_EQ(0U, rxMspOverrideGetSwitchChannelsMask(&rxConfig));
}

TEST_F(MspOverrideSwitchTest, DefaultMap)
{
    setCondition(0, BOXMSPOVERRIDE, 0);
    setCondition(1, BOXMSPOVERRIDE, 6); // AUX7 is not mappable
    setCondition(2, BOXANGLE, 1);
    EXPECT_EQ((1U << 4) | (1U << 10), rxMspOverrideGetSwitchChannelsMask(&rxConfig));
}

TEST_F(MspOverrideSwitchTest, MappedAuxChannel)
{
    setMap({ 6, 7, 1, 0, 2, 3, 4, 5 }); // TR1234AE
    setCondition(0, BOXMSPOVERRIDE, 0);
    EXPECT_EQ(1U << 2, rxMspOverrideGetSwitchChannelsMask(&rxConfig));
}

TEST_F(MspOverrideSwitchTest, LinkedMode)
{
    // The AUX channel of the linked condition itself (AUX1) is not used
    setCondition(0, BOXMSPOVERRIDE, 0, BOXANGLE);
    setCondition(1, BOXANGLE, 1);
    EXPECT_EQ(1U << 5, rxMspOverrideGetSwitchChannelsMask(&rxConfig));
}

TEST_F(MspOverrideSwitchTest, UnusableRange)
{
    // A condition with an empty range cannot set the mode on, so its channel stays available
    setCondition(0, BOXMSPOVERRIDE, 0, BOXANGLE);
    setCondition(1, BOXANGLE, 1);
    setCondition(2, BOXANGLE, 2);
    modeActivationConditionsMutable(2)->range.endStep = modeActivationConditions(2)->range.startStep;
    EXPECT_EQ(1U << 5, rxMspOverrideGetSwitchChannelsMask(&rxConfig));
}
