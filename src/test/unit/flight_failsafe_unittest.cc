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
    #include "build/debug.h"

    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "pg/rx.h"

    #include "common/axis.h"
    #include "common/maths.h"
    #include "common/bitarray.h"

    #include "fc/runtime_config.h"
    #include "fc/rc_modes.h"
    #include "fc/rc_controls.h"
    #include "fc/core.h"

    #include "flight/failsafe.h"
    #include "flight/flight_plan_nav.h"

    #include "io/beeper.h"

    #include "drivers/io.h"
    #include "rx/rx.h"

    #include "pg/autopilot.h"
    #include "pg/mavlink_gcs.h"

    extern boxBitmask_t rcModeActivationMask;
    extern uint16_t flightModeFlags;
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

uint32_t testFeatureMask = 0;
throttleStatus_e throttleStatus = THROTTLE_HIGH;

enum {
    COUNTER_MW_DISARM = 0,
};
#define CALL_COUNT_ITEM_COUNT 1

static int callCounts[CALL_COUNT_ITEM_COUNT];

#define CALL_COUNTER(item) (callCounts[item])

void resetCallCounters(void)
{
    memset(&callCounts, 0, sizeof(callCounts));
}

#define TEST_MID_RC 1495            // something other than the default 1500 will suffice.
#define TEST_MIN_CHECK 1100;
#define PERIOD_OF_10_SCONDS 10000
#define DE_ACTIVATE_ALL_BOXES 0

uint32_t sysTickUptime;

extern "C" bool gpsRescueConfiguredValue;

void configureFailsafe(void)
{
    rxConfigMutable()->midrc = TEST_MID_RC;
    rxConfigMutable()->mincheck = TEST_MIN_CHECK;

    failsafeConfigMutable()->failsafe_delay = 10; // 1 second
    failsafeConfigMutable()->failsafe_landing_time = 1; // 1.0 seconds
    failsafeConfigMutable()->failsafe_switch_mode = FAILSAFE_SWITCH_MODE_STAGE1;
    failsafeConfigMutable()->failsafe_throttle = 1200;
    failsafeConfigMutable()->failsafe_throttle_low_delay = 100; // 10 seconds
    failsafeConfigMutable()->failsafe_procedure = FAILSAFE_PROCEDURE_AUTO_LANDING;
    // NB we don't have failsafe_recovery_delay so use PERIOD_RXDATA_RECOVERY (100ms)
    sysTickUptime = 0;
}

void activateBoxFailsafe()
{
    boxBitmask_t newMask;
    bitArraySet(&newMask, BOXFAILSAFE);
    rcModeUpdate(&newMask);
}

void deactivateBoxFailsafe()
{
    boxBitmask_t newMask;
    memset(&newMask, 0, sizeof(newMask));
    rcModeUpdate(&newMask);
}

//
// Stepwise tests
//

/****************************************************************************************/
TEST(FlightFailsafeTest, TestFailsafeInitialState)
{
    // given
    configureFailsafe();
    // and
    DISABLE_ARMING_FLAG(ARMED);

    // when
    failsafeInit();
    failsafeReset();

    // then
    EXPECT_FALSE(failsafeIsMonitoring());
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
}

/****************************************************************************************/
TEST(FlightFailsafeTest, TestFailsafeStartMonitoring)
{
    // when
    failsafeStartMonitoring();

    // then
    EXPECT_TRUE(failsafeIsMonitoring());
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
}

/****************************************************************************************/
TEST(FlightFailsafeTest, TestFailsafeFirstArmedCycle)
{
    // given
    ENABLE_ARMING_FLAG(ARMED);

    // when
    sysTickUptime ++;
    failsafeOnValidDataFailed();                    // set last invalid sample to a non-zero value
    sysTickUptime += PERIOD_RXDATA_RECOVERY + 1;    // adjust time to point just past the recovery time to
    failsafeOnValidDataReceived();                  // cause a recovered link

    // and
    failsafeUpdateState();

    // then
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
}

/****************************************************************************************/
TEST(FlightFailsafeTest, TestFailsafeNotActivatedWhenReceivingData)
{
    // when
    for (sysTickUptime = 0; sysTickUptime < PERIOD_OF_10_SCONDS; sysTickUptime++) {
        failsafeOnValidDataReceived();

        failsafeUpdateState();

        // then
        EXPECT_FALSE(failsafeIsActive());
        EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
    }
}

/****************************************************************************************/
//
// Clean start
//
/****************************************************************************************/
TEST(FlightFailsafeTest, TestFailsafeDetectsRxLossAndStartsLanding)
{
    // given
    configureFailsafe();
    failsafeInit();

    DISABLE_ARMING_FLAG(ARMED);
    resetCallCounters();
    failsafeStartMonitoring();

    // then
    EXPECT_TRUE(failsafeIsMonitoring());
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());

    // given
    ENABLE_ARMING_FLAG(ARMED);
    throttleStatus = THROTTLE_HIGH;                 // throttle HIGH to go for a failsafe landing procedure
    failsafeOnValidDataReceived();

    sysTickUptime = 0;
    failsafeUpdateState();

    // then
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
    EXPECT_EQ(0, CALL_COUNTER(COUNTER_MW_DISARM));
    EXPECT_FALSE(isArmingDisabled());

    // simulate an Rx loss for the stage 1 duration
    sysTickUptime += (failsafeConfig()->failsafe_delay * MILLIS_PER_TENTH_SECOND);
    failsafeOnValidDataFailed();
    failsafeUpdateState();

    //  should be in stage 1
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
    EXPECT_EQ(0, CALL_COUNTER(COUNTER_MW_DISARM));
    EXPECT_TRUE(isArmingDisabled());

    sysTickUptime ++;                               // exceed the stage 1 period by one tick
    failsafeOnValidDataFailed();                    // confirm that we still have no valid data

    failsafeUpdateState();

    // we should now be in stage 2, landing phase
    EXPECT_TRUE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_LANDING, failsafePhase());
}

/****************************************************************************************/
TEST(FlightFailsafeTest, TestFailsafeCausesLanding)
// note this test follows on from the previous test
{
    // exceed the stage 2 landing time
    sysTickUptime += (failsafeConfig()->failsafe_landing_time * MILLIS_PER_SECOND);
    failsafeOnValidDataFailed();                    // confirm that we still have no valid data

    // when
    failsafeUpdateState();

    // expect to still be in landing phase
    EXPECT_TRUE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_LANDING, failsafePhase());

    // adjust time to point just past the landing time
    sysTickUptime++;
    failsafeOnValidDataFailed();                    // confirm that we still have no valid data

    // when
    failsafeUpdateState();

    // expect to be in monitoring mode
    EXPECT_TRUE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    EXPECT_EQ(1, CALL_COUNTER(COUNTER_MW_DISARM));
    EXPECT_TRUE(isArmingDisabled());

    // let's wait 3 seconds and still get no signal
    sysTickUptime += PERIOD_OF_3_SECONDS;
    failsafeOnValidDataFailed();                    // confirm that we still have no valid data
    // when
    failsafeUpdateState();

    // nothing should change
    EXPECT_TRUE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    EXPECT_EQ(1, CALL_COUNTER(COUNTER_MW_DISARM));
    EXPECT_TRUE(isArmingDisabled());

    // now lets get a signal while in monitoring mode
    failsafeOnValidDataReceived();
    // we must clear the first delay in failsafeOnValidDataReceived(), for which 200ms 'works'
    sysTickUptime += PERIOD_RXDATA_RECOVERY;
    failsafeOnValidDataReceived();
    failsafeUpdateState();

    // nothing should change
    EXPECT_TRUE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    EXPECT_EQ(1, CALL_COUNTER(COUNTER_MW_DISARM));
    EXPECT_TRUE(isArmingDisabled());

    sysTickUptime += PERIOD_RXDATA_RECOVERY;
    failsafeOnValidDataReceived();
    failsafeUpdateState();

    // nothing should change
    EXPECT_TRUE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    EXPECT_EQ(1, CALL_COUNTER(COUNTER_MW_DISARM));
    EXPECT_TRUE(isArmingDisabled());

    // One tick later
    sysTickUptime++;
    failsafeOnValidDataReceived();
    // when
    failsafeUpdateState();

    // we expect failsafe to finish and to revert to idle
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
    EXPECT_EQ(1, CALL_COUNTER(COUNTER_MW_DISARM)); // disarm not called repeatedly.
    EXPECT_FALSE(isArmingDisabled());
}

/****************************************************************************************/
TEST(FlightFailsafeTest, TestFailsafeDetectsRxLossAndJustDisarms)
//  Just Disarm is when throttle is low for >10s before signal loss
//  we should exit stage 1 directly into failsafe monitoring mode, and not enter landing mode
{
    ENABLE_ARMING_FLAG(ARMED);
    resetCallCounters();
    failsafeStartMonitoring();

    // set to normal initial state
    throttleStatus = THROTTLE_HIGH;                 // throttle HIGH to go for a failsafe landing procedure
    failsafeConfigMutable()->failsafe_switch_mode = FAILSAFE_SWITCH_MODE_KILL;

    sysTickUptime += PERIOD_OF_3_SECONDS;           // 3s of normality
    failsafeOnValidDataReceived();                  // we have a valid signal
    // when
    failsafeUpdateState();

    // confirm that we are in idle mode
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
    EXPECT_EQ(0, CALL_COUNTER(COUNTER_MW_DISARM));
    EXPECT_FALSE(isArmingDisabled());


    // run throttle_low for 11s
    throttleStatus = THROTTLE_LOW;                  // for failsafe 'just-disarm' procedure
    sysTickUptime += 11000;
    failsafeOnValidDataReceived();                  // set the last valid signal to now

    failsafeUpdateState();

    // check that we are still in idle mode
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
    EXPECT_EQ(0, CALL_COUNTER(COUNTER_MW_DISARM));
    EXPECT_FALSE(isArmingDisabled());

    // simulate an Rx loss for the stage 1 duration
    sysTickUptime += (failsafeConfig()->failsafe_delay * MILLIS_PER_TENTH_SECOND);
    failsafeOnValidDataFailed();
    failsafeUpdateState();

    //  should remain in stage 1
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
    EXPECT_EQ(0, CALL_COUNTER(COUNTER_MW_DISARM));
    EXPECT_TRUE(isArmingDisabled());

    sysTickUptime ++;                               // now we exceed stage 1
    failsafeOnValidDataFailed();                    // we still have no valid data
    failsafeUpdateState();

    // we should now be in stage 2 via Just Disarm, going direct to monitoring mode.
    EXPECT_TRUE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    EXPECT_EQ(1, CALL_COUNTER(COUNTER_MW_DISARM));
    EXPECT_TRUE(isArmingDisabled());

    // now lets get a signal while in monitoring mode
    failsafeOnValidDataReceived();
    // we must clear the first delay in failsafeOnValidDataReceived(), for which 200ms 'works'
    sysTickUptime += PERIOD_RXDATA_RECOVERY;
    failsafeOnValidDataReceived();
    failsafeUpdateState();

    // nothing should change
    EXPECT_TRUE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    EXPECT_EQ(1, CALL_COUNTER(COUNTER_MW_DISARM));
    EXPECT_TRUE(isArmingDisabled());

    sysTickUptime += PERIOD_RXDATA_RECOVERY;
    failsafeOnValidDataReceived();
    failsafeUpdateState();

    // nothing should change
    EXPECT_TRUE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    EXPECT_EQ(1, CALL_COUNTER(COUNTER_MW_DISARM));
    EXPECT_TRUE(isArmingDisabled());

    // One tick later
    sysTickUptime++;
    failsafeOnValidDataReceived();
    // when
    failsafeUpdateState();

    // we expect failsafe to finish and to revert to idle
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
    EXPECT_EQ(1, CALL_COUNTER(COUNTER_MW_DISARM)); // disarm not called repeatedly.
    EXPECT_FALSE(isArmingDisabled());}

/****************************************************************************************/
TEST(FlightFailsafeTest, TestFailsafeSwitchModeKill)
{
    // given
    ENABLE_ARMING_FLAG(ARMED);
    resetCallCounters();
    failsafeStartMonitoring();

    // set to normal initial state
    throttleStatus = THROTTLE_HIGH;                 // throttle HIGH to go for a failsafe landing procedure
    failsafeConfigMutable()->failsafe_switch_mode = FAILSAFE_SWITCH_MODE_KILL;

    sysTickUptime += PERIOD_OF_3_SECONDS;           // 3s of normality
    failsafeOnValidDataReceived();                  // we have a valid signal
    // when
    failsafeUpdateState();

    // confirm that we are in idle mode
    EXPECT_EQ(0, CALL_COUNTER(COUNTER_MW_DISARM));
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());

    // given
    activateBoxFailsafe();                          // activate the Kill swith

    // when
    failsafeUpdateState();                          // should failsafe immediately the kill switch is hit

    // then
    EXPECT_TRUE(failsafeIsActive());
    EXPECT_TRUE(isArmingDisabled());
    EXPECT_EQ(1, CALL_COUNTER(COUNTER_MW_DISARM));
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());

    // given
    failsafeOnValidDataReceived();                  // the link is active the whole time

    // deactivate the kill switch
    deactivateBoxFailsafe();                        // receivingRxData is immediately true

    // we should go to failsafe monitoring mode, via Landing
    EXPECT_TRUE(failsafeIsActive());
    EXPECT_TRUE(isArmingDisabled());
    EXPECT_EQ(1, CALL_COUNTER(COUNTER_MW_DISARM));
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());

    // since we didn't enter stage 2, we have one rxDataRecoveryPeriod delay to deal with
    // while within rxDataRecoveryPeriod in monitoring mode...
    sysTickUptime += PERIOD_RXDATA_RECOVERY;
    failsafeOnValidDataReceived();

    // when
    failsafeUpdateState();

    // we should still be in failsafe monitoring mode
    EXPECT_TRUE(failsafeIsActive());
    EXPECT_TRUE(isArmingDisabled());
    EXPECT_EQ(1, CALL_COUNTER(COUNTER_MW_DISARM));
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());

    // one tick later
    sysTickUptime ++;

    // when
    failsafeUpdateState();

    // we should now have exited failsafe
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
    EXPECT_EQ(1, CALL_COUNTER(COUNTER_MW_DISARM));  // disarm not called repeatedly.
    EXPECT_FALSE(isArmingDisabled());
}

/****************************************************************************************/

TEST(FlightFailsafeTest, TestFailsafeSwitchModeStage1OrStage2Drop)
// should immediately stop motors and go to monitoring mode diretly
{
    // given a clean start
    ENABLE_ARMING_FLAG(ARMED);
    resetCallCounters();
    failsafeStartMonitoring();

    // and set initial states
    throttleStatus = THROTTLE_HIGH;                 // throttle HIGH to go for a failsafe landing procedure
    failsafeConfigMutable()->failsafe_switch_mode = FAILSAFE_SWITCH_MODE_STAGE2;
    failsafeConfigMutable()->failsafe_procedure = FAILSAFE_PROCEDURE_DROP_IT;

    sysTickUptime = 0;                              // restart time from 0
    failsafeOnValidDataReceived();                  // we have a valid signal
    sysTickUptime += 3000;                          // 3s of normality

    // when
    failsafeUpdateState();

    // confirm that we are in idle mode
    EXPECT_EQ(0, CALL_COUNTER(COUNTER_MW_DISARM));
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());

    // given
    activateBoxFailsafe();                          // activate the stage 2 Drop switch
    failsafeOnValidDataFailed();                    // immediate stage 2 switch sets failsafeOnValidDataFailed

    // when
    failsafeUpdateState();                          // should activate stage2 immediately, even though signal is good

    // expect to be in monitoring mode, and to have disarmed
    EXPECT_TRUE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    EXPECT_EQ(1, CALL_COUNTER(COUNTER_MW_DISARM));
    EXPECT_TRUE(isArmingDisabled());

    // deactivate the failsafe switch
    deactivateBoxFailsafe();

    EXPECT_TRUE(failsafeIsActive());
    EXPECT_TRUE(isArmingDisabled());
    EXPECT_EQ(1, CALL_COUNTER(COUNTER_MW_DISARM));
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());

    // by next evaluation we should be out of failsafe
    sysTickUptime ++;
    // receivingRxData is immediately true because signal exists
    failsafeOnValidDataReceived();

    // when
    failsafeUpdateState();

    // we should now have exited failsafe
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
    EXPECT_EQ(1, CALL_COUNTER(COUNTER_MW_DISARM));  // disarm not called repeatedly.
    EXPECT_FALSE(isArmingDisabled());
}

/****************************************************************************************/

TEST(FlightFailsafeTest, AHeldStage2SwitchStopsRecovery)
{
    deactivateBoxFailsafe();
    failsafeStartMonitoring();
    sysTickUptime = 0;
    failsafeOnValidDataReceived();
    sysTickUptime += 3000;
    failsafeOnValidDataReceived();
    ASSERT_TRUE(failsafeIsReceivingRxData());
    EXPECT_TRUE(failsafeCanRecover());

    failsafeConfigMutable()->failsafe_switch_mode = FAILSAFE_SWITCH_MODE_STAGE2;
    activateBoxFailsafe();
    EXPECT_TRUE(failsafeIsReceivingRxData());
    EXPECT_FALSE(failsafeCanRecover());

    failsafeConfigMutable()->failsafe_switch_mode = FAILSAFE_SWITCH_MODE_STAGE1;
    EXPECT_TRUE(failsafeCanRecover());

    deactivateBoxFailsafe();
}

/****************************************************************************************/

TEST(FlightFailsafeTest, TestFailsafeSwitchModeStage2Land)
{
    // given a clean start
    ENABLE_ARMING_FLAG(ARMED);
    resetCallCounters();
    failsafeStartMonitoring();

    // and
    throttleStatus = THROTTLE_HIGH;                 // throttle HIGH to go for a failsafe landing procedure
    failsafeConfigMutable()->failsafe_switch_mode = FAILSAFE_SWITCH_MODE_STAGE2;
    failsafeConfigMutable()->failsafe_procedure = FAILSAFE_PROCEDURE_AUTO_LANDING;

    sysTickUptime = 0;                              // restart time from 0
    failsafeOnValidDataReceived();                  // we have a valid signal
    sysTickUptime += 3000;                          // 3s of normality

    // when
    failsafeUpdateState();

    // confirm that we are in idle mode
    EXPECT_EQ(0, CALL_COUNTER(COUNTER_MW_DISARM));
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());

    // given
    activateBoxFailsafe();                          // activate the stage 2 Drop switch
    failsafeOnValidDataFailed();                    // immediate stage 2 switch sets failsafeOnValidDataFailed

    // when
    failsafeUpdateState();                          // should activate stage2 immediately

    // expect to immediately be in landing mode, and not disarmed
    EXPECT_TRUE(failsafeIsActive());               // stick induced failsafe allows re-arming
    EXPECT_EQ(FAILSAFE_LANDING, failsafePhase());
    EXPECT_EQ(0, CALL_COUNTER(COUNTER_MW_DISARM));

    // should stay in landing for failsafe_landing_time (stage 2 landing period) of 1s
    sysTickUptime += failsafeConfig()->failsafe_landing_time * MILLIS_PER_SECOND;

    // when
    failsafeUpdateState();

    EXPECT_TRUE(failsafeIsActive());                    // stick induced failsafe allows re-arming
    EXPECT_EQ(FAILSAFE_LANDING, failsafePhase());
    EXPECT_EQ(0, CALL_COUNTER(COUNTER_MW_DISARM));

    // one tick later, landing time has elapsed
    sysTickUptime ++;

    // when
    failsafeUpdateState();

    // now should be in monitoring mode, with switch holding rxDataReceived false
    EXPECT_TRUE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    EXPECT_TRUE(isArmingDisabled());
    EXPECT_EQ(1, CALL_COUNTER(COUNTER_MW_DISARM));

    // given
    sysTickUptime += PERIOD_OF_3_SECONDS;               // hang around a bit waiting for switch change

    // when
    failsafeUpdateState();

    // should still be in monitoring mode because switch is still forcing receivingRxData false
    EXPECT_TRUE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    EXPECT_TRUE(isArmingDisabled());
    EXPECT_EQ(1, CALL_COUNTER(COUNTER_MW_DISARM));

    // deactivate the failsafe switch
    deactivateBoxFailsafe();

    // receivingRxData is immediately true
    // we go directly to failsafe monitoring mode, via Landing
    // however, because the switch also forces rxFlightChannelsValid false, emulating real failsafe
    // we have two delays to deal with before we can re-arm

    EXPECT_TRUE(failsafeIsActive());
    EXPECT_TRUE(isArmingDisabled());
    EXPECT_EQ(1, CALL_COUNTER(COUNTER_MW_DISARM));
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());


    // one tick later
    sysTickUptime ++;
    failsafeOnValidDataReceived();

    // when
    failsafeUpdateState();

    // we should now have exited failsafe
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
    EXPECT_EQ(1, CALL_COUNTER(COUNTER_MW_DISARM));  // disarm not called repeatedly.
    EXPECT_FALSE(isArmingDisabled());
}


/****************************************************************************************/
//
// Clean start
//
/****************************************************************************************/
TEST(FlightFailsafeTest, TestFailsafeNotActivatedWhenDisarmedAndRXLossIsDetected)
{
    // given
    resetCallCounters();
    configureFailsafe();

    // and
    failsafeInit();

    // and ** WE ARE DISARMED **
    DISABLE_ARMING_FLAG(ARMED);

    // when failsafe starts
    failsafeStartMonitoring();

    // and
    sysTickUptime = 0;                              // restart time from 0
    failsafeOnValidDataReceived();                  // we have a valid signal
    sysTickUptime += 3000;                          // 3s of normality

    // when
    failsafeUpdateState();

    // confirm that we are in idle mode
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
    EXPECT_EQ(0, CALL_COUNTER(COUNTER_MW_DISARM));

    // and that arming is not disabled
    EXPECT_FALSE(isArmingDisabled());

    // simulate an Rx loss for the stage 1 duration
    sysTickUptime += (failsafeConfig()->failsafe_delay * MILLIS_PER_TENTH_SECOND);
    failsafeOnValidDataFailed();
    failsafeUpdateState();

    // within stage 1 time from a true failsafe while disarmed, stage 2 should normally not be active
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
    EXPECT_EQ(0, CALL_COUNTER(COUNTER_MW_DISARM));

    // arming is disabled due to setArmingDisabled in stage 1 due to failsafeOnValidDataFailed()
    EXPECT_FALSE(failsafeIsActive());

   // given
    sysTickUptime++;                                // adjust time to point just past stage 1
    failsafeOnValidDataFailed();                    // would normally enter stage 2, but we are disarmed
    failsafeUpdateState();

    // expect that we do not enter failsafe stage 2, ie no change from above
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
    EXPECT_EQ(0, CALL_COUNTER(COUNTER_MW_DISARM));

    // the lock on the aux channels persists at fixed stage 1 values until recovery time
    EXPECT_TRUE(isArmingDisabled());

    // allow signal received for the recovery time
    sysTickUptime += PERIOD_RXDATA_RECOVERY;
    failsafeOnValidDataReceived();
    failsafeUpdateState();

    // no change in failsafe state (still idle)
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
    EXPECT_EQ(0, CALL_COUNTER(COUNTER_MW_DISARM));

    // but now arming is possible
    EXPECT_FALSE(isArmingDisabled());
}

/****************************************************************************************/

static void runGpsRescueProcedure(bool rescueConfigured)
{
    ENABLE_ARMING_FLAG(ARMED);
    resetCallCounters();
    deactivateBoxFailsafe();
    configureFailsafe();
    failsafeInit();
    failsafeReset();
    failsafeStartMonitoring();

    gpsRescueConfiguredValue = rescueConfigured;
    throttleStatus = THROTTLE_HIGH;
    failsafeConfigMutable()->failsafe_switch_mode = FAILSAFE_SWITCH_MODE_STAGE2;
    failsafeConfigMutable()->failsafe_procedure = FAILSAFE_PROCEDURE_GPS_RESCUE;

    sysTickUptime = 0;
    failsafeOnValidDataReceived();
    sysTickUptime += 3000;
    failsafeUpdateState();

    activateBoxFailsafe();
    failsafeOnValidDataFailed();
    failsafeUpdateState();
}

TEST(FlightFailsafeTest, TestFailsafeGpsRescueProcedureEntersRescueWhenConfigured)
{
    runGpsRescueProcedure(true);

    EXPECT_TRUE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_GPS_RESCUE, failsafePhase());
    EXPECT_EQ(0, CALL_COUNTER(COUNTER_MW_DISARM));

    deactivateBoxFailsafe();
    gpsRescueConfiguredValue = true;
}

TEST(FlightFailsafeTest, TestFailsafeGpsRescueProcedureLandsWhenUnconfigured)
{
    // FAILSAFE_GPS_RESCUE never times out, so without a rescue controller the
    // aircraft must be handed to the landing procedure instead of being left
    // to fly on rxfail values.
    runGpsRescueProcedure(false);

    EXPECT_TRUE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_LANDING, failsafePhase());

    // and the landing timer must actually disarm it
    sysTickUptime += failsafeConfig()->failsafe_landing_time * MILLIS_PER_SECOND + 1;
    failsafeOnValidDataFailed();
    failsafeUpdateState();
    EXPECT_EQ(1, CALL_COUNTER(COUNTER_MW_DISARM));

    deactivateBoxFailsafe();
    gpsRescueConfiguredValue = true;
}


//
// rx-loss policy tests (flight plan / AUTOPILOT)
//
/****************************************************************************************/

extern "C" {
    extern bool testSticksActive;
    extern bool testFlightPlanActive;
    extern flightPlanNavState_e testFlightPlanState;
}

class FlightFailsafeAutopilotTest : public ::testing::Test {
protected:
    void SetUp() override {
        resetCallCounters();
        configureFailsafe();
        failsafeConfigMutable()->failsafe_procedure = FAILSAFE_PROCEDURE_AUTO_LANDING;

        flightModeFlags = 0;
        testSticksActive = false;
        testFlightPlanActive = false;
        testFlightPlanState = FP_NAV_IDLE;
        throttleStatus = THROTTLE_HIGH;
        deactivateBoxFailsafe();

        failsafeInit();
        failsafeReset(); // tests in this fixture are self-contained, not sequential
        ENABLE_ARMING_FLAG(ARMED);
        failsafeStartMonitoring();

        sysTickUptime = 0;
        failsafeOnValidDataReceived();
    }

    void TearDown() override {
        flightModeFlags = 0;
        DISABLE_ARMING_FLAG(ARMED);
        testSticksActive = false;
        testFlightPlanActive = false;
    }

    void startMission() {
        ENABLE_FLIGHT_MODE(AUTOPILOT_MODE);
        testFlightPlanActive = true;
        testFlightPlanState = FP_NAV_TARGETING;
    }

    void keepThrottleLowBeforeRxLoss() {
        // Complete link recovery so the low-throttle interval is observed
        // during normal flight rather than during failsafe entry.
        sysTickUptime++;
        failsafeOnValidDataFailed();
        sysTickUptime += PERIOD_RXDATA_RECOVERY + 1;
        failsafeOnValidDataReceived();
        failsafeUpdateState();
        ASSERT_EQ(FAILSAFE_IDLE, failsafePhase());

        // Prime the deadline with high throttle, then leave the pilot stick low
        // while the flight plan continues to control autonomous thrust.
        throttleStatus = THROTTLE_HIGH;
        failsafeUpdateState();
        throttleStatus = THROTTLE_LOW;
        sysTickUptime += 13000;
        failsafeOnValidDataReceived();
        failsafeUpdateState();
        ASSERT_EQ(FAILSAFE_IDLE, failsafePhase());
    }

    void loseRxIntoStage2() {
        sysTickUptime += (failsafeConfig()->failsafe_delay * MILLIS_PER_TENTH_SECOND) + 1;
        failsafeOnValidDataFailed();
        failsafeUpdateState();
        ASSERT_TRUE(failsafeIsActive());
    }

    void tickLinkStillDown(uint32_t ms) {
        sysTickUptime += ms;
        failsafeOnValidDataFailed();
        failsafeUpdateState();
    }
};

TEST_F(FlightFailsafeAutopilotTest, ContinuePolicyEntersAutopilotPhase)
{
    autopilotConfigMutable()->rxLossPolicy = AP_RX_LOSS_CONTINUE;
    startMission();
    loseRxIntoStage2();

    EXPECT_EQ(FAILSAFE_AUTOPILOT, failsafePhase());
    EXPECT_TRUE(FLIGHT_MODE(FAILSAFE_MODE));
    EXPECT_EQ(0, CALL_COUNTER(COUNTER_MW_DISARM));

    // Mission keeps flying well past the auto-landing timer.
    tickLinkStillDown(30000);
    EXPECT_EQ(FAILSAFE_AUTOPILOT, failsafePhase());
    EXPECT_EQ(0, CALL_COUNTER(COUNTER_MW_DISARM));
}

TEST_F(FlightFailsafeAutopilotTest, LandPolicyForcesAutoLandingOverConfiguredProcedure)
{
    failsafeConfigMutable()->failsafe_procedure = FAILSAFE_PROCEDURE_DROP_IT;
    autopilotConfigMutable()->rxLossPolicy = AP_RX_LOSS_LAND;
    startMission();
    loseRxIntoStage2();

    // DROP_IT would have gone straight to LANDED; LAND policy overrides to a landing.
    EXPECT_EQ(FAILSAFE_LANDING, failsafePhase());
    EXPECT_EQ(0, CALL_COUNTER(COUNTER_MW_DISARM));
}

TEST_F(FlightFailsafeAutopilotTest, LowThrottleDoesNotBypassContinuePolicy)
{
    autopilotConfigMutable()->rxLossPolicy = AP_RX_LOSS_CONTINUE;
    startMission();
    keepThrottleLowBeforeRxLoss();

    loseRxIntoStage2();

    EXPECT_EQ(FAILSAFE_AUTOPILOT, failsafePhase());
    EXPECT_EQ(0, CALL_COUNTER(COUNTER_MW_DISARM));
}

TEST_F(FlightFailsafeAutopilotTest, LowThrottleDoesNotBypassLandPolicy)
{
    autopilotConfigMutable()->rxLossPolicy = AP_RX_LOSS_LAND;
    startMission();
    keepThrottleLowBeforeRxLoss();

    loseRxIntoStage2();

    EXPECT_EQ(FAILSAFE_LANDING, failsafePhase());
    EXPECT_EQ(0, CALL_COUNTER(COUNTER_MW_DISARM));
}

TEST_F(FlightFailsafeAutopilotTest, LowThrottleStillDisarmsWithoutActiveFlightPlan)
{
    keepThrottleLowBeforeRxLoss();

    loseRxIntoStage2();

    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    EXPECT_EQ(1, CALL_COUNTER(COUNTER_MW_DISARM));
}

TEST_F(FlightFailsafeAutopilotTest, DisablePolicyRunsConfiguredProcedure)
{
    autopilotConfigMutable()->rxLossPolicy = AP_RX_LOSS_DISABLE;
    startMission();
    loseRxIntoStage2();

    EXPECT_EQ(FAILSAFE_LANDING, failsafePhase());
}

TEST_F(FlightFailsafeAutopilotTest, ContinuePolicyWithCompletedMissionFallsThrough)
{
    autopilotConfigMutable()->rxLossPolicy = AP_RX_LOSS_CONTINUE;
    startMission();
    testFlightPlanState = FP_NAV_COMPLETE;
    loseRxIntoStage2();

    EXPECT_EQ(FAILSAFE_LANDING, failsafePhase());
}

TEST_F(FlightFailsafeAutopilotTest, AutopilotPhaseFallsBackWhenMissionAborts)
{
    autopilotConfigMutable()->rxLossPolicy = AP_RX_LOSS_CONTINUE;
    startMission();
    loseRxIntoStage2();
    ASSERT_EQ(FAILSAFE_AUTOPILOT, failsafePhase());

    testFlightPlanState = FP_NAV_ABORTED;
    tickLinkStillDown(100);

    EXPECT_EQ(FAILSAFE_LANDING, failsafePhase());
}

TEST_F(FlightFailsafeAutopilotTest, AutopilotPhaseFallsBackWhenModeDisengages)
{
    autopilotConfigMutable()->rxLossPolicy = AP_RX_LOSS_CONTINUE;
    startMission();
    loseRxIntoStage2();
    ASSERT_EQ(FAILSAFE_AUTOPILOT, failsafePhase());

    // e.g. GPS fix lost: the mode gate disengaged the mission
    DISABLE_FLIGHT_MODE(AUTOPILOT_MODE);
    tickLinkStillDown(100);

    EXPECT_EQ(FAILSAFE_LANDING, failsafePhase());
}

TEST_F(FlightFailsafeAutopilotTest, AutopilotPhaseGoesToLandedOnDisarm)
{
    autopilotConfigMutable()->rxLossPolicy = AP_RX_LOSS_CONTINUE;
    startMission();
    loseRxIntoStage2();
    ASSERT_EQ(FAILSAFE_AUTOPILOT, failsafePhase());

    // e.g. the mission landing detector disarmed at touchdown
    DISABLE_ARMING_FLAG(ARMED);
    tickLinkStillDown(100);

    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    EXPECT_EQ(1, CALL_COUNTER(COUNTER_MW_DISARM));
}

TEST_F(FlightFailsafeAutopilotTest, AutopilotPhaseRecoversWithRxAndSticks)
{
    autopilotConfigMutable()->rxLossPolicy = AP_RX_LOSS_CONTINUE;
    startMission();
    loseRxIntoStage2();
    ASSERT_EQ(FAILSAFE_AUTOPILOT, failsafePhase());

    // RX returns, but sticks are centred: pilot has not taken over yet.
    sysTickUptime += PERIOD_RXDATA_RECOVERY + 1;
    failsafeOnValidDataReceived();
    failsafeUpdateState();
    EXPECT_EQ(FAILSAFE_AUTOPILOT, failsafePhase());

    // Stick input hands control back.
    testSticksActive = true;
    sysTickUptime += 100;
    failsafeOnValidDataReceived();
    failsafeUpdateState();
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
}

// GCS-loss failsafe and GCS recovery

extern "C" {
    extern bool testGcsLost;
}

class FlightFailsafeGcsTest : public FlightFailsafeAutopilotTest {
protected:
    void SetUp() override {
        FlightFailsafeAutopilotTest::SetUp();
        testGcsLost = false;
        mavlinkGcsConfigMutable()->failsafeAction = MAVLINK_GCS_FS_ACTION_AUTO_LAND;
        mavlinkGcsConfigMutable()->failsafeTimeoutS = 5;
        sysTickUptime += 1;
        failsafeOnValidDataReceived();
        sysTickUptime += 2000;
        failsafeOnValidDataReceived();
        ASSERT_TRUE(failsafeIsReceivingRxData());
        failsafeUpdateState();
        ASSERT_EQ(FAILSAFE_IDLE, failsafePhase());
    }

    void TearDown() override {
        testGcsLost = false;
        mavlinkGcsConfigMutable()->failsafeAction = MAVLINK_GCS_FS_ACTION_OFF;
        FlightFailsafeAutopilotTest::TearDown();
    }

    void tickLinkUp(uint32_t ms) {
        sysTickUptime += ms;
        failsafeOnValidDataReceived();
        failsafeUpdateState();
    }
};

TEST_F(FlightFailsafeGcsTest, GcsLossStartsConfiguredActionWhileRcIsUp)
{
    testGcsLost = true;
    tickLinkUp(10);

    EXPECT_TRUE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_LANDING, failsafePhase());
    EXPECT_EQ(0, CALL_COUNTER(COUNTER_MW_DISARM));
}

TEST_F(FlightFailsafeGcsTest, GcsLossGpsRescueAction)
{
    mavlinkGcsConfigMutable()->failsafeAction = MAVLINK_GCS_FS_ACTION_GPS_RESCUE;
    testGcsLost = true;
    tickLinkUp(10);

    EXPECT_EQ(FAILSAFE_GPS_RESCUE, failsafePhase());
}

TEST_F(FlightFailsafeGcsTest, GcsLossAutoLandOverridesRescueProcedure)
{
    failsafeConfigMutable()->failsafe_procedure = FAILSAFE_PROCEDURE_GPS_RESCUE;
    testGcsLost = true;
    tickLinkUp(10);

    EXPECT_TRUE(failsafeGcsLossActive());
    EXPECT_EQ(FAILSAFE_LANDING, failsafePhase());
}

TEST_F(FlightFailsafeGcsTest, GcsGpsRescueActionUsesGpsRescue)
{
    failsafeConfigMutable()->failsafe_procedure = FAILSAFE_PROCEDURE_AUTO_LANDING;
    EXPECT_FALSE(failsafeUsesGpsRescue());

    mavlinkGcsConfigMutable()->failsafeAction = MAVLINK_GCS_FS_ACTION_GPS_RESCUE;
    EXPECT_TRUE(failsafeUsesGpsRescue());

    mavlinkGcsConfigMutable()->failsafeAction = MAVLINK_GCS_FS_ACTION_OFF;
    failsafeConfigMutable()->failsafe_procedure = FAILSAFE_PROCEDURE_GPS_RESCUE;
    EXPECT_TRUE(failsafeUsesGpsRescue());
}

TEST_F(FlightFailsafeGcsTest, GcsLossOffDoesNothing)
{
    mavlinkGcsConfigMutable()->failsafeAction = MAVLINK_GCS_FS_ACTION_OFF;
    testGcsLost = true;
    tickLinkUp(10);

    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
    EXPECT_FALSE(FLIGHT_MODE(FAILSAFE_MODE));
}

TEST_F(FlightFailsafeGcsTest, GcsLossWithThrottleLowDoesNotJustDisarm)
{
    throttleStatus = THROTTLE_LOW;
    tickLinkUp(13000);
    testGcsLost = true;
    tickLinkUp(10);

    EXPECT_EQ(FAILSAFE_LANDING, failsafePhase());
    EXPECT_EQ(0, CALL_COUNTER(COUNTER_MW_DISARM));
}

TEST_F(FlightFailsafeGcsTest, GcsReturnAloneDoesNotEndGcsLossLanding)
{
    testGcsLost = true;
    tickLinkUp(10);
    testGcsLost = false;
    tickLinkUp(10);
    EXPECT_EQ(FAILSAFE_LANDING, failsafePhase());

    failsafeRequestRecovery();
    tickLinkUp(10);
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
}

TEST_F(FlightFailsafeGcsTest, SticksEndGcsLossFailsafeAndItStartsOncePerLoss)
{
    testGcsLost = true;
    tickLinkUp(10);
    testSticksActive = true;
    tickLinkUp(10);
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());

    testSticksActive = false;
    tickLinkUp(10);
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());

    testGcsLost = false;
    tickLinkUp(10);
    testGcsLost = true;
    tickLinkUp(10);
    EXPECT_EQ(FAILSAFE_LANDING, failsafePhase());
}

TEST_F(FlightFailsafeGcsTest, RecoveryRequestEndsRxLossRescueOnceLinkIsBack)
{
    mavlinkGcsConfigMutable()->failsafeAction = MAVLINK_GCS_FS_ACTION_OFF;
    failsafeConfigMutable()->failsafe_procedure = FAILSAFE_PROCEDURE_GPS_RESCUE;
    loseRxIntoStage2();
    ASSERT_EQ(FAILSAFE_GPS_RESCUE, failsafePhase());

    failsafeRequestRecovery();
    tickLinkStillDown(10);
    EXPECT_EQ(FAILSAFE_GPS_RESCUE, failsafePhase());

    tickLinkUp(1);
    tickLinkUp(2000);
    ASSERT_TRUE(failsafeIsReceivingRxData());
    EXPECT_EQ(FAILSAFE_GPS_RESCUE, failsafePhase());

    failsafeRequestRecovery();
    tickLinkUp(10);
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
    EXPECT_FALSE(FLIGHT_MODE(GPS_RESCUE_MODE));
}

/****************************************************************************************/
// STUBS

extern "C" {
float rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT];
float rcCommand[4];
int16_t debug[DEBUG16_VALUE_COUNT];
uint8_t debugMode = 0;
bool isUsingSticksToArm = true;

PG_REGISTER(rxConfig_t, rxConfig, PG_RX_CONFIG, 0);

// Return system uptime in milliseconds (rollover in 49 days)
uint32_t millis(void)
{
    return sysTickUptime;
}

uint32_t micros(void)
{
    return millis() * 1000;
}

throttleStatus_e calculateThrottleStatus()
{
    return throttleStatus;
}

bool gpsRescueConfiguredValue = true;
bool gpsRescueIsConfigured(void)
{
    return gpsRescueConfiguredValue;
}

void delay(uint32_t) {}

bool featureIsEnabled(uint32_t mask)
{
    return (mask & testFeatureMask);
}

void disarm(flightLogDisarmReason_e)
{
    callCounts[COUNTER_MW_DISARM]++;
}

void beeper(beeperMode_e mode)
{
    UNUSED(mode);
}

bool isUsingSticksForArming(void)
{
    return isUsingSticksToArm;
}

bool testGcsLost = false;
bool mavlinkGcsLostFor(timeMs_t, timeMs_t)
{
    return testGcsLost;
}

bool testSticksActive = false;
bool areSticksActive(uint8_t stickPercentLimit)
{
    UNUSED(stickPercentLimit);
    return testSticksActive;
}

bool testFlightPlanActive = false;
flightPlanNavState_e testFlightPlanState = FP_NAV_IDLE;

bool flightPlanNavIsActive(void)
{
    return testFlightPlanActive;
}

flightPlanNavState_e flightPlanNavGetState(void)
{
    return testFlightPlanState;
}

void beeperConfirmationBeeps(uint8_t beepCount) { UNUSED(beepCount); }

bool crashRecoveryModeActive(void) { return false; }

bool testAltHoldActive = false;
bool isAltHoldActive(void) { return testAltHoldActive; }
float testVerticalVelocityCmS = 0.0f;
float getAltitudeDerivativeControl(void) { return testVerticalVelocityCmS; }
void pinioBoxTaskControl(void) {}

bool usbCableIsInserted(void)
{
    return false;
}

bool mspSerialIsConfiguratorActive(void)
{
    return false;
}
}

TEST_F(FlightFailsafeGcsTest, GcsLossMissionFallsBackWhenItAbortsWhileRcIsUp)
{
    autopilotConfigMutable()->rxLossPolicy = AP_RX_LOSS_CONTINUE;
    startMission();
    testGcsLost = true;
    tickLinkUp(10);
    ASSERT_EQ(FAILSAFE_AUTOPILOT, failsafePhase());

    tickLinkUp(100);
    EXPECT_EQ(FAILSAFE_AUTOPILOT, failsafePhase());

    testFlightPlanState = FP_NAV_ABORTED;
    tickLinkUp(100);
    EXPECT_EQ(FAILSAFE_LANDING, failsafePhase());
}

extern "C" {
    extern bool testAltHoldActive;
    extern float testVerticalVelocityCmS;
}

class FlightFailsafeAltHoldLandingTest : public FlightFailsafeGcsTest {
protected:
    void SetUp() override {
        FlightFailsafeGcsTest::SetUp();
        landingTimeMs = failsafeConfig()->failsafe_landing_time * MILLIS_PER_SECOND;
        autopilotConfigMutable()->landingDescentRate = 10;
        testAltHoldActive = true;
        testVerticalVelocityCmS = -10.0f;
        testGcsLost = true;
        tickLinkUp(10);
        ASSERT_EQ(FAILSAFE_LANDING, failsafePhase());
    }

    void TearDown() override {
        testAltHoldActive = false;
        testVerticalVelocityCmS = 0.0f;
        FlightFailsafeGcsTest::TearDown();
    }

    uint32_t landingTimeMs = 0;
};

TEST_F(FlightFailsafeAltHoldLandingTest, KeepsLandingPastTheLandingTimeWhileItComesDown)
{
    for (int i = 0; i < 6; i++) {
        tickLinkUp(landingTimeMs / 2);
    }
    tickLinkUp(1);
    EXPECT_EQ(FAILSAFE_LANDING, failsafePhase());
    EXPECT_EQ(0, CALL_COUNTER(COUNTER_MW_DISARM));
}

TEST_F(FlightFailsafeAltHoldLandingTest, DisarmsWhenItStopsComingDownForTheLandingTime)
{
    tickLinkUp(landingTimeMs);
    testVerticalVelocityCmS = 0.0f;
    tickLinkUp(landingTimeMs);
    EXPECT_EQ(FAILSAFE_LANDING, failsafePhase());

    tickLinkUp(1);
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    EXPECT_EQ(1, CALL_COUNTER(COUNTER_MW_DISARM));
}

TEST_F(FlightFailsafeAltHoldLandingTest, SlowDriftOnTheGroundDoesNotStartTheTimeAgain)
{
    testVerticalVelocityCmS = -4.0f;
    tickLinkUp(landingTimeMs / 2);
    tickLinkUp(landingTimeMs / 2);
    tickLinkUp(1);
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
}

TEST_F(FlightFailsafeAltHoldLandingTest, WithoutAltHoldTheLandingTimeIsFixed)
{
    testAltHoldActive = false;
    tickLinkUp(landingTimeMs / 2);
    tickLinkUp(landingTimeMs / 2);
    tickLinkUp(1);
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
}
