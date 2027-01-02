/*
 * This file is part of Cleanflight.
 *
 * Cleanflight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Cleanflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Cleanflight.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdint.h>
#include <stdbool.h>

#include <limits.h>

extern "C" {
    #include "platform.h"

    #include "pg/rx.h"
    #include "build/debug.h"
    #include "drivers/io.h"
    #include "fc/rc_controls.h"
    #include "fc/runtime_config.h"
    #include "flight/failsafe.h"
    #include "rx/rx.h"
    #include "fc/rc_modes.h"
    #include "common/maths.h"
    #include "common/utils.h"
    #include "config/feature.h"
    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "io/beeper.h"

    extern boxBitmask_t rcModeActivationMask;
    int16_t debug[DEBUG16_VALUE_COUNT];
    uint8_t debugMode = 0;
    uint8_t armingFlags = 0;

    bool isPulseValid(uint16_t pulseDuration);
    void detectAndApplySignalLossBehaviour(void);
    extern bool rxSignalReceived;
    extern uint8_t rxChannelCount;
    extern float rcRaw[MAX_SUPPORTED_RC_CHANNEL_COUNT];
    extern uint32_t validRxSignalTimeout[MAX_SUPPORTED_RC_CHANNEL_COUNT];

    extern uint8_t rxChannelCount;
    extern float rcRaw[MAX_SUPPORTED_RC_CHANNEL_COUNT];
    extern rxRuntimeState_t rxRuntimeState;
    void readRxChannelsApplyRanges(void);

    PG_RESET_TEMPLATE(featureConfig_t, featureConfig,
        .enabledFeatures = 0
    );

    PG_REGISTER(flight3DConfig_t, flight3DConfig, PG_MOTOR_3D_CONFIG, 0);
    PG_REGISTER(failsafeConfig_t, failsafeConfig, PG_FAILSAFE_CONFIG, 0);
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

#define DE_ACTIVATE_ALL_BOXES   0

typedef struct testData_s {
    bool isPPMDataBeingReceived;
    bool isPWMDataBeingReceived;
} testData_t;

static testData_t testData;
static bool testFailsafeActive = false;
static bool testGcsLoss = false;

class RxStage2Test : public ::testing::Test {
protected:
    static constexpr int auxChannel = NON_AUX_CHANNEL_COUNT;

    void SetUp() override
    {
        memset(&rcModeActivationMask, 0, sizeof(rcModeActivationMask));
        rxConfigMutable()->rx_min_usec = 885;
        rxConfigMutable()->rx_max_usec = 2115;
        rxConfigMutable()->midrc = 1500;
        failsafeConfigMutable()->failsafe_throttle = 1200;
        rxFailsafeChannelConfigsMutable(auxChannel)->mode = RX_FAILSAFE_MODE_HOLD;

        rxSignalReceived = true;
        rxChannelCount = NON_AUX_CHANNEL_COUNT + 1;
        rcRaw[ROLL] = 1600;
        rcRaw[PITCH] = 1400;
        rcRaw[YAW] = 1550;
        rcRaw[THROTTLE] = 1700;
        rcRaw[auxChannel] = 1100;
        rcData[auxChannel] = rcUsToNorm(1900);

        testFailsafeActive = true;
    }

    void TearDown() override
    {
        testFailsafeActive = false;
        testGcsLoss = false;
    }

    static float channelUs(int channel)
    {
        return rcNormToUs(rcData[channel]);
    }
};

TEST_F(RxStage2Test, GcsLossLandsOnFailsafeThrottleAndPassesLiveAux)
{
    testGcsLoss = true;

    detectAndApplySignalLossBehaviour();

    EXPECT_FLOAT_EQ(1200, channelUs(THROTTLE));
    EXPECT_FLOAT_EQ(1600, channelUs(ROLL));
    EXPECT_FLOAT_EQ(1400, channelUs(PITCH));
    EXPECT_FLOAT_EQ(1550, channelUs(YAW));
    EXPECT_FLOAT_EQ(1100, channelUs(auxChannel));
}

TEST_F(RxStage2Test, GcsLossWithRxLostHoldsAux)
{
    testGcsLoss = true;
    rxSignalReceived = false;

    detectAndApplySignalLossBehaviour();

    EXPECT_FLOAT_EQ(1200, channelUs(THROTTLE));
    EXPECT_FLOAT_EQ(1500, channelUs(ROLL));
    EXPECT_FLOAT_EQ(1900, channelUs(auxChannel));
}

TEST_F(RxStage2Test, GcsLossWithDeadFlightChannelHoldsAux)
{
    testGcsLoss = true;
    rcRaw[ROLL] = 0;
    validRxSignalTimeout[ROLL] = 0;

    detectAndApplySignalLossBehaviour();

    EXPECT_FALSE(rxAreFlightChannelsValid());
    EXPECT_FLOAT_EQ(1500, channelUs(ROLL));
    EXPECT_FLOAT_EQ(1200, channelUs(THROTTLE));
    EXPECT_FLOAT_EQ(1900, channelUs(auxChannel));
}

TEST_F(RxStage2Test, GcsLossWithBriefFlightChannelDropPassesLiveAux)
{
    testGcsLoss = true;
    rcRaw[ROLL] = 0;
    validRxSignalTimeout[ROLL] = 300;

    detectAndApplySignalLossBehaviour();

    EXPECT_TRUE(rxAreFlightChannelsValid());
    EXPECT_FLOAT_EQ(1100, channelUs(auxChannel));
}

TEST_F(RxStage2Test, Stage2WithoutGcsLossKeepsValidThrottleAndHeldAux)
{
    detectAndApplySignalLossBehaviour();

    EXPECT_FLOAT_EQ(1700, channelUs(THROTTLE));
    EXPECT_FLOAT_EQ(1900, channelUs(auxChannel));
}

#if 0 //!! valid pulse handling has changed so these test now test removed functions
TEST(RxTest, TestValidFlightChannels)
{
    // given
    memset(&testData, 0, sizeof(testData));
    memset(&rcModeActivationMask, 0, sizeof(rcModeActivationMask)); // BOXFAILSAFE must be OFF

    // and
    rxConfigMutable()->rx_min_usec = 1000;
    rxConfigMutable()->rx_max_usec = 2000;

    // and
    modeActivationConditionsMutable(0)->auxChannelIndex = 0;
    modeActivationConditionsMutable(0)->modeId = BOXARM;
    modeActivationConditionsMutable(0)->range.startStep = CHANNEL_VALUE_TO_STEP(CHANNEL_RANGE_MIN);
    modeActivationConditionsMutable(0)->range.endStep = CHANNEL_VALUE_TO_STEP(1600);

    analyzeModeActivationConditions();

    // when
    rxInit();

    // then (ARM channel should be positioned just 1 step above active range to init to OFF)
    EXPECT_EQ(1625, rcData[modeActivationConditions(0)->auxChannelIndex + NON_AUX_CHANNEL_COUNT]);

    // given
    rxResetFlightChannelStatus();

    // and
    for (uint8_t channelIndex = 0; channelIndex < MAX_SUPPORTED_RC_CHANNEL_COUNT; channelIndex++) {
        bool validPulse = isPulseValid(1500);
        rxUpdateFlightChannelStatus(channelIndex, validPulse);
    }

    // then
    EXPECT_TRUE(rxHaveValidFlightChannels());
}

TEST(RxTest, TestValidFlightChannelsHighArm)
{
    // given
    memset(&testData, 0, sizeof(testData));
    memset(&rcModeActivationMask, 0, sizeof(rcModeActivationMask)); // BOXFAILSAFE must be OFF

    // and
    rxConfigMutable()->rx_min_usec = 1000;
    rxConfigMutable()->rx_max_usec = 2000;

    // and
    modeActivationConditionsMutable(0)->auxChannelIndex = 0;
    modeActivationConditionsMutable(0)->modeId = BOXARM;
    modeActivationConditionsMutable(0)->range.startStep = CHANNEL_VALUE_TO_STEP(1400);
    modeActivationConditionsMutable(0)->range.endStep = CHANNEL_VALUE_TO_STEP(CHANNEL_RANGE_MAX);

    analyzeModeActivationConditions();

    // when
    rxInit();

    // then (ARM channel should be positioned just 1 step below active range to init to OFF)
    EXPECT_EQ(1375, rcData[modeActivationConditions(0)->auxChannelIndex + NON_AUX_CHANNEL_COUNT]);

    // given
    rxResetFlightChannelStatus();

    // and
    for (uint8_t channelIndex = 0; channelIndex < MAX_SUPPORTED_RC_CHANNEL_COUNT; channelIndex++) {
        bool validPulse = isPulseValid(1500);
        rxUpdateFlightChannelStatus(channelIndex, validPulse);
    }

    // then
    EXPECT_TRUE(rxHaveValidFlightChannels());
}

TEST(RxTest, TestInvalidFlightChannels)
{
    // given
    memset(&testData, 0, sizeof(testData));

    // and
    rxConfigMutable()->rx_min_usec = 1000;
    rxConfigMutable()->rx_max_usec = 2000;

    // and
    modeActivationConditionsMutable(0)->auxChannelIndex = 0;
    modeActivationConditionsMutable(0)->modeId = BOXARM;
    modeActivationConditionsMutable(0)->range.startStep = CHANNEL_VALUE_TO_STEP(1400);
    modeActivationConditionsMutable(0)->range.endStep = CHANNEL_VALUE_TO_STEP(CHANNEL_RANGE_MAX);

    analyzeModeActivationConditions();

    // and
    uint16_t channelPulses[MAX_SUPPORTED_RC_CHANNEL_COUNT];
    memset(&channelPulses, 1500, sizeof(channelPulses));

    // and
    rxInit();

    // then (ARM channel should be positioned just 1 step below active range to init to OFF)
    EXPECT_EQ(1375, rcData[modeActivationConditions(0)->auxChannelIndex + NON_AUX_CHANNEL_COUNT]);

    // and
    for (uint8_t stickChannelIndex = 0; stickChannelIndex < STICK_CHANNEL_COUNT; stickChannelIndex++) {
        // given
        rxResetFlightChannelStatus();

        for (uint8_t otherStickChannelIndex = 0; otherStickChannelIndex < STICK_CHANNEL_COUNT; otherStickChannelIndex++) {
            channelPulses[otherStickChannelIndex] = rxConfig()->rx_min_usec;
        }
        channelPulses[stickChannelIndex] = rxConfig()->rx_min_usec - 1;

        // when
        for (uint8_t channelIndex = 0; channelIndex < MAX_SUPPORTED_RC_CHANNEL_COUNT; channelIndex++) {
            bool validPulse = isPulseValid(channelPulses[channelIndex]);
            rxUpdateFlightChannelStatus(channelIndex, validPulse);
        }

        // then
        EXPECT_FALSE(rxHaveValidFlightChannels());

        // given
        rxResetFlightChannelStatus();

        for (uint8_t otherStickChannelIndex = 0; otherStickChannelIndex < STICK_CHANNEL_COUNT; otherStickChannelIndex++) {
            channelPulses[otherStickChannelIndex] = rxConfig()->rx_max_usec;
        }
        channelPulses[stickChannelIndex] = rxConfig()->rx_max_usec + 1;

        // when
        for (uint8_t channelIndex = 0; channelIndex < MAX_SUPPORTED_RC_CHANNEL_COUNT; channelIndex++) {
            bool validPulse = isPulseValid(channelPulses[channelIndex]);
            rxUpdateFlightChannelStatus(channelIndex, validPulse);
        }

        // then
        EXPECT_FALSE(rxHaveValidFlightChannels());
    }
}
#endif

// Channel map (rcmap) tests

TEST(RxTest, ParseRcChannelsFullMap)
{
    rxConfig_t config = {};
    parseRcChannels("TAER1234", &config);

    EXPECT_EQ(1, config.rcmap[ROLL]);
    EXPECT_EQ(2, config.rcmap[PITCH]);
    EXPECT_EQ(3, config.rcmap[YAW]);
    EXPECT_EQ(0, config.rcmap[THROTTLE]);
    EXPECT_EQ(4, config.rcmap[AUX1]);
    EXPECT_EQ(7, config.rcmap[AUX4]);
    EXPECT_TRUE(rcmapIsValid(config.rcmap));
}

TEST(RxTest, ParseRcChannelsCarMapLeavesRollPitchUnmapped)
{
    rxConfig_t config = {};
    parseRcChannels("TR1234--", &config);

    EXPECT_EQ(RCMAP_UNMAPPED_INDEX, config.rcmap[ROLL]);
    EXPECT_EQ(RCMAP_UNMAPPED_INDEX, config.rcmap[PITCH]);
    EXPECT_EQ(0, config.rcmap[THROTTLE]);
    EXPECT_EQ(1, config.rcmap[YAW]);
    EXPECT_EQ(2, config.rcmap[AUX1]);
    EXPECT_EQ(5, config.rcmap[AUX4]);
    EXPECT_TRUE(rcmapIsValid(config.rcmap));
}

TEST(RxTest, RcmapIsValidRejectsUnmappedThrottle)
{
    rxConfig_t config = {};
    parseRcChannels("AER-1234", &config);

    EXPECT_FALSE(rcmapIsValid(config.rcmap));
}

TEST(RxTest, RcmapIsValidRejectsDuplicateAndOutOfRangeChannels)
{
    uint8_t duplicate[RX_MAPPABLE_CHANNEL_COUNT] = { 0, 1, 2, 3, 4, 5, 6, 6 };
    EXPECT_FALSE(rcmapIsValid(duplicate));

    uint8_t outOfRange[RX_MAPPABLE_CHANNEL_COUNT] = { 0, 1, 2, 3, 4, 5, 6, 8 };
    EXPECT_FALSE(rcmapIsValid(outOfRange));

    uint8_t unmappedAux[RX_MAPPABLE_CHANNEL_COUNT] = { 0, 1, 2, 3, 4, 5, RCMAP_UNMAPPED_INDEX, RCMAP_UNMAPPED_INDEX };
    EXPECT_TRUE(rcmapIsValid(unmappedAux));
}

TEST(RxTest, RcmapToStringRoundTrips)
{
    const char *maps[] = { "AETR1234", "TAER1234", "TR1234--", "RT--1234", "T-------" };
    for (const char *map : maps) {
        rxConfig_t config = {};
        char buf[RX_MAPPABLE_CHANNEL_COUNT + 1];
        parseRcChannels(map, &config);
        rcmapToString(config.rcmap, buf);
        EXPECT_STREQ(map, buf);
    }
}

static float rawChannelValue(const rxRuntimeState_t *state, uint8_t channel)
{
    UNUSED(state);
    return 1000 + channel; // value identifies which radio channel was read
}

TEST(RxTest, ReadChannelsUsesMidrcForUnmappedFunctions)
{
    parseRcChannels("TR1234--", rxConfigMutable());
    rxConfigMutable()->midrc = 1500;
    rxRuntimeState.rcReadRawFn = rawChannelValue;
    for (int i = 0; i < NON_AUX_CHANNEL_COUNT; i++) {
        scaleRangefInit(&rxRuntimeState.scaleRange[i], 0, 1, 0, 1); // identity
    }
    rxChannelCount = 10;

    readRxChannelsApplyRanges();

    EXPECT_EQ(1500, rcRaw[ROLL]);
    EXPECT_EQ(1500, rcRaw[PITCH]);
    EXPECT_EQ(1000, rcRaw[THROTTLE]);
    EXPECT_EQ(1001, rcRaw[YAW]);
    EXPECT_EQ(1002, rcRaw[AUX1]);
    EXPECT_EQ(1005, rcRaw[AUX4]);
    // channels beyond the mappable range are read straight through
    EXPECT_EQ(1008, rcRaw[8]);
    EXPECT_EQ(1009, rcRaw[9]);
}

// STUBS

extern "C" {
    void failsafeOnValidDataFailed() {}
    void failsafeOnValidDataReceived() {}

    void failsafeOnRxSuspend(uint32_t ) {}
    void failsafeOnRxResume(void) {}
    bool failsafeIsActive(void) { return testFailsafeActive; }
    bool failsafeGcsLossActive(void) { return testGcsLoss; }
    bool failsafeIsReceivingRxData(void) { return true; }
    uint32_t failsafeFailurePeriodMs(void) { return 400; }
    uint16_t flightModeFlags = 0;

    uint32_t micros(void) { return 0; }
    uint32_t millis(void) { return 0; }

    bool isPPMDataBeingReceived(void) {
        return testData.isPPMDataBeingReceived;
    }

    bool isPWMDataBeingReceived(void) {
        return testData.isPWMDataBeingReceived;
    }

    void resetPPMDataReceivedState(void) {}
    bool rxMspFrameComplete(void) { return false; }

    void crsfRxInit(const rxConfig_t *, rxRuntimeState_t *) {}
    void ibusInit(const rxConfig_t *, rxRuntimeState_t *) {}
    void jetiExBusInit(const rxConfig_t *, rxRuntimeState_t *) {}
    void sbusInit(const rxConfig_t *, rxRuntimeState_t *) {}
    void spektrumInit(const rxConfig_t *, rxRuntimeState_t *) {}
    void sumdInit(const rxConfig_t *, rxRuntimeState_t *) {}
    void sumhInit(const rxConfig_t *, rxRuntimeState_t *) {}
    void xBusInit(const rxConfig_t *, rxRuntimeState_t *) {}
    void rxMspInit(const rxConfig_t *, rxRuntimeState_t *) {}
    void rxPwmInit(const rxConfig_t *, rxRuntimeState_t *) {}
    void setArmingDisabled(armingDisableFlags_e flag) { UNUSED(flag); }
    void unsetArmingDisabled(armingDisableFlags_e flag) { UNUSED(flag); }
    bool taskUpdateRxMainInProgress(void) { return true; }
    float pt1FilterGain(float f_cut, float dT)
    {
        UNUSED(f_cut);
        UNUSED(dT);
        return 0.0;
    }

    void pt1FilterInit(pt1Filter_t *filter, float k)
    {
        UNUSED(filter);
        UNUSED(k);
    }

    void pt1FilterUpdateCutoff(pt1Filter_t *filter, float k)
    {
        UNUSED(filter);
        UNUSED(k);
    }

    float pt1FilterApply(pt1Filter_t *filter, float input)
    {
        UNUSED(filter);
        UNUSED(input);
        return 0.0;
    }

    void pinioBoxTaskControl(void) {}
}
