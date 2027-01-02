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

extern "C" {
    #include "platform.h"

    #include "common/time.h"
    #include "drivers/vtx_common.h"
    #include "drivers/vtx_table.h"
    #include "fc/runtime_config.h"
    #include "io/serial.h"
    #include "io/vtx.h"
    #include "io/vtx_msp.h"
    #include "msp/msp.h"
    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "pg/vtx_table.h"
    #include "rx/rx.h"

    static uint8_t mspFrame[15];
    bool cliMode;
    extern mspVtxStatus_e mspVtxStatus;
    void prepareMspFrame(uint8_t *mspFrame);
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

static timeUs_t disarmTimeUs;
static bool sharedCrsf;
static bool failsafe;
static uint8_t sentPower;
static const mspDescriptor_t vtxDescriptor = 0;
static const mspDescriptor_t secondPortDescriptor = 1;
static const mspDescriptor_t telemetryDescriptor = 2;

class VtxMspUnitTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        pgResetAll();
        vtxTableInit();
        cliMode = false;
        armingFlags = 0;
        vtxMspOnDisarm();
        mspVtxStatus = MSP_VTX_STATUS_OFFLINE;
        sharedCrsf = false;
        failsafe = false;
        sentPower = 0;
        rxRuntimeState.serialrxProvider = SERIALRX_CRSF;
        vtxSettingsConfigMutable()->vtx_type = VTXDEV_MSP;
        vtxSettingsConfigMutable()->vtx_uart = SERIAL_PORT_UART1;
        ASSERT_TRUE(vtxMspInit());
    }

    void disarmAt(timeUs_t now, uint8_t flags = WAS_EVER_ARMED)
    {
        armingFlags = flags;
        disarmTimeUs = now;
        vtxMspOnDisarm();
    }
};

TEST_F(VtxMspUnitTest, LoadsVersionOneWithoutDelay)
{
    // Original v1 layout, including the padding byte before the frequency.
    const uint8_t stored[] = {1, 2, 3, 0, 0xa8, 0x16, 0xb4, 0x14, 1, 1, VTXDEV_MSP, SERIAL_PORT_UART2};
    const pgRegistry_t *reg = pgFind(PG_VTX_SETTINGS_CONFIG);

    ASSERT_NE(nullptr, reg);
    vtxSettingsConfigMutable()->mspDisarmDelay = 10;
    ASSERT_TRUE(pgLoad(reg, stored, sizeof(stored), 1));
    EXPECT_EQ(5800, vtxSettingsConfig()->freq);
    EXPECT_EQ(3, vtxSettingsConfig()->power);
    EXPECT_EQ(VTXDEV_MSP, vtxSettingsConfig()->vtx_type);
    EXPECT_EQ(SERIAL_PORT_UART2, vtxSettingsConfig()->vtx_uart);
    EXPECT_EQ(0, vtxSettingsConfig()->mspDisarmDelay);
}

TEST_F(VtxMspUnitTest, ConfiguredDelayDoesNotStartAtBoot)
{
    disarmTimeUs = 0;
    vtxSettingsConfigMutable()->mspDisarmDelay = 10;
    vtxSettingsConfigMutable()->power = 3;
    vtxSettingsConfigMutable()->lowPowerDisarm = VTX_LOW_POWER_DISARM_ALWAYS;
    ASSERT_TRUE(vtxMspInit());

    EXPECT_FALSE(vtxMspIsDisarmDelayActive());
    vtxMspUpdateDisarmDelay(200000);
    prepareMspFrame(mspFrame);
    EXPECT_EQ(1, mspFrame[3]);
}

TEST_F(VtxMspUnitTest, FirstCrashFlipDisarmStartsDelay)
{
    vtxSettingsConfigMutable()->mspDisarmDelay = 10;
    vtxSettingsConfigMutable()->power = 3;
    for (auto mode : {VTX_LOW_POWER_DISARM_ALWAYS, VTX_LOW_POWER_DISARM_UNTIL_FIRST_ARM}) {
        vtxSettingsConfigMutable()->lowPowerDisarm = mode;
        // A crash flip clears ARMED without setting WAS_EVER_ARMED.
        disarmAt(3000000, 0);
        EXPECT_TRUE(vtxMspIsDisarmDelayActive());
        vtxMspUpdateDisarmDelay(disarmTimeUs + 9999999);
        prepareMspFrame(mspFrame);
        EXPECT_EQ(3, mspFrame[3]);
        vtxMspUpdateDisarmDelay(disarmTimeUs + 10000000);
        EXPECT_FALSE(vtxMspIsDisarmDelayActive());
        prepareMspFrame(mspFrame);
        EXPECT_EQ(1, mspFrame[3]);
    }
}

TEST_F(VtxMspUnitTest, DelayStartsAtDisarmEvenWithoutPolling)
{
    vtxSettingsConfigMutable()->mspDisarmDelay = 10;
    disarmAt(1000000);
    vtxMspUpdateDisarmDelay(15000000);
    EXPECT_FALSE(vtxMspIsDisarmDelayActive());

    // No status request or VTX task ran during the next flight.
    disarmAt(16000000);
    vtxMspUpdateDisarmDelay(25999999);
    EXPECT_TRUE(vtxMspIsDisarmDelayActive());
    vtxMspUpdateDisarmDelay(26000000);
    EXPECT_FALSE(vtxMspIsDisarmDelayActive());
    disarmAt(26100000);
    vtxMspUpdateDisarmDelay(26200000);
    EXPECT_TRUE(vtxMspIsDisarmDelayActive());
    armingFlags |= ARMED;
    vtxMspUpdateDisarmDelay(26300000);
    EXPECT_FALSE(vtxMspIsDisarmDelayActive());
}

TEST_F(VtxMspUnitTest, ExpirySurvivesLongIdleAndTimerWrap)
{
    vtxSettingsConfigMutable()->mspDisarmDelay = 10;
    vtxSettingsConfigMutable()->power = 3;
    vtxSettingsConfigMutable()->lowPowerDisarm = VTX_LOW_POWER_DISARM_ALWAYS;
    disarmAt(900000);
    vtxMspUpdateDisarmDelay(10899999);
    prepareMspFrame(mspFrame);
    EXPECT_EQ(3, mspFrame[3]);
    vtxMspUpdateDisarmDelay(10900000);
    prepareMspFrame(mspFrame);
    EXPECT_EQ(1, mspFrame[3]);
    vtxMspUpdateDisarmDelay(disarmTimeUs + (1u << 31));
    EXPECT_FALSE(vtxMspIsDisarmDelayActive());
    vtxMspUpdateDisarmDelay(disarmTimeUs + 1);
    EXPECT_FALSE(vtxMspIsDisarmDelayActive());
    vtxMspUpdateDisarmDelay(disarmTimeUs + 2);
    prepareMspFrame(mspFrame);
    EXPECT_EQ(1, mspFrame[3]);

    disarmAt(TIMEUS_MAX - 4999999);
    vtxMspUpdateDisarmDelay(4999999);
    EXPECT_TRUE(vtxMspIsDisarmDelayActive());
    vtxMspUpdateDisarmDelay(5000000);
    EXPECT_FALSE(vtxMspIsDisarmDelayActive());
    disarmAt(0);
    vtxMspUpdateDisarmDelay(0);
    EXPECT_TRUE(vtxMspIsDisarmDelayActive());
}

TEST_F(VtxMspUnitTest, OfflineTaskExpiresDelayWithoutStatusRequests)
{
    vtxSettingsConfigMutable()->mspDisarmDelay = 1;
    disarmAt(3000000);
    vtxUpdate(4000000);
    // The next status request arrives one full timer cycle after disarm.
    vtxMspUpdateDisarmDelay(3000000);
    EXPECT_FALSE(vtxMspIsDisarmDelayActive());
    disarmAt(3000000);
    vtxMspUpdateDisarmDelay(3000000);
    EXPECT_TRUE(vtxMspIsDisarmDelayActive());
}

TEST_F(VtxMspUnitTest, CliExpiresDelayWithoutSendingVtxCommands)
{
    mspVtxStatus = MSP_VTX_STATUS_READY;
    vtxSettingsConfigMutable()->mspDisarmDelay = 10;
    vtxSettingsConfigMutable()->lowPowerDisarm = VTX_LOW_POWER_DISARM_ALWAYS;
    disarmAt(1000000);
    cliMode = true;
    vtxUpdate(11000000);
    EXPECT_EQ(0, sentPower);
    cliMode = false;

    // The first status request after CLI exit arrives one timer wrap later.
    vtxMspUpdateDisarmDelay(2000000);
    EXPECT_FALSE(vtxMspIsDisarmDelayActive());
}

TEST_F(VtxMspUnitTest, PowerIndexMatchesMspPowerDuringAndAfterDelay)
{
    vtxTableConfigMutable()->powerLevels = 3;
    vtxTableConfigMutable()->powerValues[0] = 14;
    vtxTableConfigMutable()->powerValues[1] = 20;
    vtxTableConfigMutable()->powerValues[2] = 27;
    vtxTableInit();
    mspVtxStatus = MSP_VTX_STATUS_READY;
    vtxSettingsConfigMutable()->power = 3;
    vtxSettingsConfigMutable()->lowPowerDisarm = VTX_LOW_POWER_DISARM_ALWAYS;
    vtxSettingsConfigMutable()->mspDisarmDelay = 10;

    // Allow a second tick if the first one checks the previous power level.
    vtxUpdate(400000);
    vtxUpdate(600000);
    armingFlags = ARMED;
    vtxUpdate(1000000);
    vtxUpdate(1200000);
    uint8_t power = 0;

    ASSERT_TRUE(vtxCommonGetPowerIndex(vtxCommonDevice(), &power));
    ASSERT_EQ(3, power);
    ASSERT_EQ(3, sentPower);

    disarmAt(2000000);
    vtxUpdate(2200000);
    vtxUpdate(2400000);
    ASSERT_TRUE(vtxCommonGetPowerIndex(vtxCommonDevice(), &power));
    EXPECT_EQ(3, sentPower);
    EXPECT_EQ(sentPower, power);

    vtxUpdate(12000000);
    vtxUpdate(12200000);
    ASSERT_TRUE(vtxCommonGetPowerIndex(vtxCommonDevice(), &power));
    EXPECT_EQ(1, sentPower);
    EXPECT_EQ(sentPower, power);
}

TEST_F(VtxMspUnitTest, MspDelayDoesNotDeferSmartAudioLowPower)
{
    vtxVTable_t table = {};
    table.getDeviceType = [](const vtxDevice_t *) {
        return VTXDEV_SMARTAUDIO;
    };
    vtxDevice_t smartAudio = { &table };
    vtxDevice_t *msp = vtxCommonDevice();

    vtxCommonSetDevice(&smartAudio);
    vtxSettingsConfigMutable()->lowPowerDisarm = VTX_LOW_POWER_DISARM_ALWAYS;
    vtxSettingsConfigMutable()->mspDisarmDelay = 10;
    disarmAt(1000000);
    EXPECT_TRUE(vtxIsLowPowerDisarmed());
    vtxCommonSetDevice(msp);
}

TEST_F(VtxMspUnitTest, ReadyTaskSendsLowPowerOnlyAtExpiry)
{
    mspVtxStatus = MSP_VTX_STATUS_READY;
    vtxSettingsConfigMutable()->mspDisarmDelay = 1;
    vtxSettingsConfigMutable()->lowPowerDisarm = VTX_LOW_POWER_DISARM_ALWAYS;
    vtxSettingsConfigMutable()->power = 3;
    vtxCommonProcess(vtxCommonDevice(), 500000);
    armingFlags = ARMED;
    vtxCommonProcess(vtxCommonDevice(), 1000000);
    EXPECT_EQ(3, sentPower);
    sentPower = 0;

    // The last power update was more than half a timer cycle ago.
    disarmAt(2200000000u);
    vtxUpdate(disarmTimeUs + 999999);
    EXPECT_EQ(0, sentPower);
    vtxUpdate(disarmTimeUs + 1000000);
    EXPECT_EQ(1, sentPower);
    sentPower = 0;
    vtxUpdate(disarmTimeUs + (1u << 31));
    EXPECT_EQ(0, sentPower);
}

TEST_F(VtxMspUnitTest, RespectsPowerModesAndFailsafe)
{
    disarmAt(2000000);
    vtxSettingsConfigMutable()->power = 3;
    vtxSettingsConfigMutable()->lowPowerDisarm = VTX_LOW_POWER_DISARM_ALWAYS;
    EXPECT_FALSE(vtxMspIsDisarmDelayActive());
    prepareMspFrame(mspFrame);
    EXPECT_EQ(1, mspFrame[3]);
    failsafe = true;
    prepareMspFrame(mspFrame);
    EXPECT_EQ(3, mspFrame[3]);
    failsafe = false;
    vtxSettingsConfigMutable()->mspDisarmDelay = 60;
    for (auto mode : {VTX_LOW_POWER_DISARM_OFF, VTX_LOW_POWER_DISARM_UNTIL_FIRST_ARM}) {
        vtxSettingsConfigMutable()->lowPowerDisarm = mode;
        disarmAt(disarmTimeUs + 61000000);
        vtxMspUpdateDisarmDelay(disarmTimeUs + 59999999);
        EXPECT_TRUE(vtxMspIsDisarmDelayActive());
        vtxMspUpdateDisarmDelay(disarmTimeUs + 60000000);
        prepareMspFrame(mspFrame);
        EXPECT_EQ(3, mspFrame[3]);
    }
}

TEST_F(VtxMspUnitTest, OnlyDirectVtxPortCanOverrideArm)
{
    EXPECT_TRUE(vtxMspIsDirectPort(vtxDescriptor));
    EXPECT_FALSE(vtxMspIsDirectPort(secondPortDescriptor));
    EXPECT_FALSE(vtxMspIsDirectPort(telemetryDescriptor));
    sharedCrsf = true;
    EXPECT_FALSE(vtxMspIsDirectPort(telemetryDescriptor));
    EXPECT_FALSE(vtxMspIsDirectPort(-1));
}

TEST_F(VtxMspUnitTest, DirectPortFollowsConfiguredVtxUart)
{
    vtxSettingsConfigMutable()->vtx_uart = SERIAL_PORT_UART2;
    ASSERT_TRUE(vtxMspInit());

    EXPECT_TRUE(vtxMspIsDirectPort(secondPortDescriptor));
    EXPECT_FALSE(vtxMspIsDirectPort(vtxDescriptor));
}

TEST_F(VtxMspUnitTest, TestVtxMspPacket)
{
    vtxSettingsConfigMutable()->band = 1;
    vtxSettingsConfigMutable()->channel = 2;
    vtxSettingsConfigMutable()->power = 3;
    vtxSettingsConfigMutable()->freq = 5800;
    vtxSettingsConfigMutable()->pitModeFreq = 5300;
    vtxSettingsConfigMutable()->lowPowerDisarm = VTX_LOW_POWER_DISARM_ALWAYS;

    vtxTableConfigMutable()->bands = 4;
    vtxTableConfigMutable()->channels = 5;
    vtxTableConfigMutable()->powerLevels = 6;

    uint8_t expectedFrame[15] = {5, 1, 2, 1, 0, 168, 22, 0, 1, 180, 20, 1, 4, 5, 6};

    prepareMspFrame(mspFrame);

    for (int i = 0; i < 15; i++) {
        EXPECT_EQ(expectedFrame[i], mspFrame[i]);
    }
}

TEST_F(VtxMspUnitTest, TestVtxMspReady)
{
    mspVtxStatus = MSP_VTX_STATUS_OFFLINE;
    vtxTableConfigMutable()->bands = 0;
    vtxTableConfigMutable()->channels = 0;
    vtxTableConfigMutable()->powerLevels = 0;

    setMspVtxDeviceStatusReady(0);

    EXPECT_EQ(MSP_VTX_STATUS_OFFLINE, mspVtxStatus);

    vtxTableConfigMutable()->bands = 1;
    vtxTableConfigMutable()->channels = 1;
    vtxTableConfigMutable()->powerLevels = 1;

    setMspVtxDeviceStatusReady(1); // testing wrong descriptor

    EXPECT_EQ(MSP_VTX_STATUS_OFFLINE, mspVtxStatus);

    setMspVtxDeviceStatusReady(0);

    EXPECT_EQ(MSP_VTX_STATUS_READY, mspVtxStatus);
}

// STUBS

extern "C" {

    #include "build/debug.h"
    #include "fc/rc_modes.h"

    uint8_t debugMode = 0;
    int16_t debug[DEBUG16_VALUE_COUNT];

    rxRuntimeState_t rxRuntimeState = rxRuntimeState_t();

    bool IS_RC_MODE_ACTIVE(boxId_e) {return false;}
    void beeperConfirmationBeeps(uint8_t) {}
    void saveConfigAndNotify(void) {}
    void crsfRxSendTelemetryData(void) {}
    void crsfRxWriteTelemetryData(const void *, int) {}

    timeUs_t getLastDisarmTimeUs(void)
    {
        return disarmTimeUs;
    }

    bool failsafeIsActive(void)
    {
        return failsafe;
    }

    bool isSerialPortShared(serialPortIdentifier_e, uint16_t, serialPortFunction_e)
    {
        return sharedCrsf;
    }

    bool isRangeActive(uint8_t , const channelRange_t *) {return true;}

    int mspSerialPush(serialPortIdentifier_e, uint8_t, uint8_t *data, int, mspDirection_e, mspVersion_e)
    {
        sentPower = data[3];
        return 0;
    }

    void tfp_sprintf(char *, char*, ...) {}

    mspDescriptor_t getMspSerialPortDescriptor(serialPortIdentifier_e port)
    {
        if (port == SERIAL_PORT_UART2) {
            return secondPortDescriptor;
        }
        return (port == SERIAL_PORT_UART1 && !sharedCrsf) ? vtxDescriptor : -1;
    }

    mspDescriptor_t getMspTelemetryDescriptor(void)
    {
        return telemetryDescriptor;
    }

    void mspCmsUpdateStatusString(void) {}
}
