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
#include <string.h>

extern "C" {

#include "platform.h"
#include "drivers/barometer/barometer.h"
#include "drivers/barometer/barometer_icp20100.h"
#include "drivers/bus.h"
#include "drivers/bus_i2c.h"
#include "drivers/time.h"

bool icp20100VersionSupported(uint8_t version);
bool icp20100VersionRequiresOtp(uint8_t version, uint8_t bootStatus);
int32_t icp20100SignExtend20(uint32_t value);
void icp20100DecodeFrame(const uint8_t data[6], int32_t *rawPressure, int32_t *rawTemperature);
void icp20100ConvertRaw(int32_t rawPressure, int32_t rawTemperature, int32_t *pressure, int32_t *temperature);
void icp20100Calculate(int32_t *pressure, int32_t *temperature);
bool icp20100AcceptSample(uint8_t *samplesToDiscard);
bool icp20100LoadOtpTrim(const extDevice_t *dev, uint8_t version);
bool icp20100ReadUP(baroDev_t *baro);

extern int32_t icp20100RawPressure;
extern int32_t icp20100RawTemperature;
extern bool icp20100SampleValid;
extern uint8_t icp20100SamplesToDiscard;

}

#include "gtest/gtest.h"

typedef struct {
    uint8_t reg;
    uint8_t value;
} registerWrite_t;

static uint8_t simulatedRegisters[256];
static unsigned registerReadCount[256];
static registerWrite_t registerWrites[64];
static unsigned registerWriteCount;
static unsigned transferStartAttempts;
static bool simulatedBusBusy;
static bool simulatedBusError;
static uint8_t fifoBytesToTransfer;
static bool overflowBeforeFifoRead;
static bool failContinuousDummyRead;
static int failReadRegister;
static int timeoutWriteRegister;
static uint8_t timeoutWriteValue;
static timeUs_t simulatedTimeUs;
static timeUs_t registerReadTimeUs;
static uint8_t fifoData[16 * 6];
static unsigned dummyReadCount;
static unsigned registeredDeviceCount;
static busDevice_t simulatedBus;
static baroDev_t simulatedBaro;
static struct {
    volatile i2cTransferResult_e *result;
    uint8_t *data;
    uint8_t reg;
    uint8_t length;
    bool read;
} queued;

static void completeTransfer()
{
    ASSERT_NE(nullptr, queued.result);
    const bool ok = queued.read
        ? busReadRegisterBuffer(&simulatedBaro.dev, queued.reg, queued.data, queued.length)
        : busWriteRegister(&simulatedBaro.dev, queued.reg, *queued.data);
    *queued.result = ok ? I2C_TRANSFER_COMPLETE : I2C_TRANSFER_ERROR;
    queued.result = nullptr;
    simulatedBusBusy = false;
}

static bool runSample()
{
    for (unsigned poll = 0; poll < 8; poll++) {
        EXPECT_FALSE(icp20100ReadUP(&simulatedBaro));
        if (!queued.result) {
            ADD_FAILURE() << "No transaction queued";
            return false;
        }
        const bool last = queued.reg == 0;
        completeTransfer();
        if (last) {
            return icp20100ReadUP(&simulatedBaro);
        }
    }
    ADD_FAILURE() << "Sample did not finish";
    return false;
}

static void resetSimulatedDevice(void)
{
    memset(simulatedRegisters, 0, sizeof(simulatedRegisters));
    memset(registerReadCount, 0, sizeof(registerReadCount));
    memset(registerWrites, 0, sizeof(registerWrites));
    registerWriteCount = 0;
    transferStartAttempts = 0;
    simulatedBusBusy = false;
    simulatedBusError = false;
    fifoBytesToTransfer = 6;
    overflowBeforeFifoRead = false;
    failContinuousDummyRead = false;
    failReadRegister = -1;
    timeoutWriteRegister = -1;
    timeoutWriteValue = 0;
    simulatedTimeUs = 0;
    registerReadTimeUs = 0;
    memset(fifoData, 0, sizeof(fifoData));
    dummyReadCount = 0;
    registeredDeviceCount = 0;
    memset(&simulatedBus, 0, sizeof(simulatedBus));
    memset(&simulatedBaro, 0, sizeof(simulatedBaro));
    simulatedBus.busType = BUS_TYPE_I2C;
    simulatedBaro.dev.bus = &simulatedBus;

    simulatedRegisters[0x05] = 0xC0;
    simulatedRegisters[0x06] = 0x80;
    simulatedRegisters[0x07] = 0x8A;
    simulatedRegisters[0xBF] = 0xF0;
    simulatedRegisters[0xCD] = 0x01;

    icp20100RawPressure = 0;
    icp20100RawTemperature = 0;
    icp20100SampleValid = false;
    icp20100SamplesToDiscard = 0;
}

static void encodeFrame(uint8_t *frame, int32_t pressure, int32_t temperature)
{
    const uint32_t encodedPressure = static_cast<uint32_t>(pressure) & 0xFFFFF;
    const uint32_t encodedTemperature = static_cast<uint32_t>(temperature) & 0xFFFFF;
    frame[0] = encodedPressure;
    frame[1] = encodedPressure >> 8;
    frame[2] = encodedPressure >> 16;
    frame[3] = encodedTemperature;
    frame[4] = encodedTemperature >> 8;
    frame[5] = encodedTemperature >> 16;
}

static int findRegisterWrite(uint8_t reg, uint8_t value, unsigned start = 0)
{
    for (unsigned i = start; i < registerWriteCount; i++) {
        if (registerWrites[i].reg == reg && registerWrites[i].value == value) {
            return i;
        }
    }
    return -1;
}

TEST(baroIcp20100Test, RecognizesDocumentedAsicVersions)
{
    EXPECT_TRUE(icp20100VersionSupported(0x00));
    EXPECT_TRUE(icp20100VersionSupported(0xB2));
    EXPECT_FALSE(icp20100VersionSupported(0x01));
    EXPECT_FALSE(icp20100VersionSupported(0xB1));

    EXPECT_TRUE(icp20100VersionRequiresOtp(0x00, 0xF0));
    EXPECT_FALSE(icp20100VersionRequiresOtp(0x00, 0xF1));
    EXPECT_FALSE(icp20100VersionRequiresOtp(0xB2, 0x00));
}

TEST(baroIcp20100Test, SignExtendsTwentyBitSamples)
{
    EXPECT_EQ(0, icp20100SignExtend20(0x00000));
    EXPECT_EQ(524287, icp20100SignExtend20(0x7FFFF));
    EXPECT_EQ(-524288, icp20100SignExtend20(0x80000));
    EXPECT_EQ(-1, icp20100SignExtend20(0xFFFFF));
}

TEST(baroIcp20100Test, DecodesPressureFirstFifoFrame)
{
    // Pressure -131072 (0xE0000), temperature +262144 (0x40000).
    const uint8_t frame[6] = { 0x00, 0x00, 0xFE, 0x00, 0x00, 0xA4 };
    int32_t rawPressure;
    int32_t rawTemperature;

    icp20100DecodeFrame(frame, &rawPressure, &rawTemperature);

    EXPECT_EQ(-131072, rawPressure);
    EXPECT_EQ(262144, rawTemperature);
}

TEST(baroIcp20100Test, ConvertsOfficialFormulaAnchorPoints)
{
    int32_t pressure;
    int32_t temperature;

    icp20100ConvertRaw(0, 0, &pressure, &temperature);
    EXPECT_EQ(70000, pressure);
    EXPECT_EQ(2500, temperature);

    icp20100ConvertRaw(-131072, -262144, &pressure, &temperature);
    EXPECT_EQ(30000, pressure);
    EXPECT_EQ(-4000, temperature);

    icp20100ConvertRaw(131072, 262144, &pressure, &temperature);
    EXPECT_EQ(110000, pressure);
    EXPECT_EQ(9000, temperature);
}

TEST(baroIcp20100Test, DiscardsFirSettlingSamplesThenAcceptsData)
{
    uint8_t samplesToDiscard = 2;

    EXPECT_FALSE(icp20100AcceptSample(&samplesToDiscard));
    EXPECT_EQ(1, samplesToDiscard);
    EXPECT_FALSE(icp20100AcceptSample(&samplesToDiscard));
    EXPECT_EQ(0, samplesToDiscard);
    EXPECT_TRUE(icp20100AcceptSample(&samplesToDiscard));
}

TEST(baroIcp20100Test, LoadsVersionATrimFromOtpInDocumentedOrder)
{
    resetSimulatedDevice();
    const extDevice_t dev = {};

    ASSERT_TRUE(icp20100LoadOtpTrim(&dev, 0x00));

    // F8 offset[5:0], F9 gain[2:0], and FA HFOSC[6:0].
    EXPECT_EQ(0xEA, simulatedRegisters[0x05]);
    EXPECT_EQ(0xD5, simulatedRegisters[0x06]);
    EXPECT_EQ(0xDA, simulatedRegisters[0x07]);
    EXPECT_EQ(0xF1, simulatedRegisters[0xBF]);
    EXPECT_EQ(0x00, simulatedRegisters[0xBE]);
    EXPECT_EQ(0x00, simulatedRegisters[0xC0]);

    const int otpEnabled = findRegisterWrite(0xAC, 0x03);
    const int otpDisabled = findRegisterWrite(0xAC, 0x00);
    const int trimWritten = findRegisterWrite(0x05, 0xEA);
    const int registersLocked = findRegisterWrite(0xBE, 0x00);
    const int standbySelected = findRegisterWrite(0xC0, 0x00);

    ASSERT_GE(otpEnabled, 0);
    ASSERT_GE(otpDisabled, 0);
    ASSERT_GE(trimWritten, 0);
    ASSERT_GE(registersLocked, 0);
    ASSERT_GE(standbySelected, 0);
    EXPECT_LT(otpEnabled, otpDisabled);
    EXPECT_LT(otpDisabled, trimWritten);
    EXPECT_LT(trimWritten, registersLocked);
    EXPECT_LT(registersLocked, standbySelected);
}

TEST(baroIcp20100Test, SkipsOtpForVersionBAndAlreadyBootedVersionA)
{
    resetSimulatedDevice();
    const extDevice_t dev = {};

    EXPECT_TRUE(icp20100LoadOtpTrim(&dev, 0xB2));
    EXPECT_EQ(0U, registerWriteCount);

    resetSimulatedDevice();
    simulatedRegisters[0xBF] = 0xF1;
    EXPECT_TRUE(icp20100LoadOtpTrim(&dev, 0x00));
    EXPECT_EQ(0U, registerWriteCount);

    EXPECT_FALSE(icp20100LoadOtpTrim(&dev, 0xB1));
}

TEST(baroIcp20100Test, DetectConfiguresMode2AtDrainSafeCadence)
{
    resetSimulatedDevice();
    simulatedRegisters[0x0C] = 0x63;
    simulatedRegisters[0xD3] = 0xB2;

    ASSERT_TRUE(icp20100Detect(&simulatedBaro));
    EXPECT_EQ(0x63, simulatedBaro.dev.busType_u.i2c.address);
    EXPECT_EQ(17000, simulatedBaro.up_delay);
    EXPECT_TRUE(simulatedBaro.combined_read);
    EXPECT_EQ(1U, registeredDeviceCount);
    EXPECT_GE(findRegisterWrite(0xC4, 0x80), 0);
    EXPECT_GE(findRegisterWrite(0xC0, 0x48), 0);
}

TEST(baroIcp20100Test, DetectionFailureRestoresDefaultAddressAndDoesNotRegister)
{
    resetSimulatedDevice();
    simulatedRegisters[0x0C] = 0x00;

    EXPECT_FALSE(icp20100Detect(&simulatedBaro));
    EXPECT_EQ(0, simulatedBaro.dev.busType_u.i2c.address);
    EXPECT_EQ(0U, registeredDeviceCount);
}

TEST(baroIcp20100Test, LateDetectionFailureReturnsDeviceToStandby)
{
    resetSimulatedDevice();
    simulatedRegisters[0x0C] = 0x63;
    simulatedRegisters[0xD3] = 0xB2;
    failContinuousDummyRead = true;

    EXPECT_FALSE(icp20100Detect(&simulatedBaro));
    EXPECT_GE(findRegisterWrite(0xC0, 0x48), 0);
    EXPECT_EQ(0, simulatedRegisters[0xC0]);
    EXPECT_EQ(0, simulatedBaro.dev.busType_u.i2c.address);
    EXPECT_EQ(0U, registeredDeviceCount);
}

TEST(baroIcp20100Test, ContinuousModeWriteAppliedBeforeTimeoutReturnsToStandby)
{
    resetSimulatedDevice();
    simulatedRegisters[0x0C] = 0x63;
    simulatedRegisters[0xD3] = 0xB2;
    timeoutWriteRegister = 0xC0;
    timeoutWriteValue = 0x48;

    EXPECT_FALSE(icp20100Detect(&simulatedBaro));
    EXPECT_GE(findRegisterWrite(0xC0, 0x48), 0);
    EXPECT_EQ(0, simulatedRegisters[0xC0]);
    EXPECT_EQ(0U, registeredDeviceCount);
}

TEST(baroIcp20100Test, FullFifoYieldsBetweenFramesAndPublishesOnlyTheNewest)
{
    resetSimulatedDevice();
    simulatedRegisters[0xC4] = 0x30;
    icp20100SamplesToDiscard = 14;
    encodeFrame(&fifoData[15 * 6], -12345, 23456);

    for (unsigned i = 0; i < 16; i++) {
        EXPECT_EQ(i == 15, runSample());
        EXPECT_EQ(i == 15, icp20100SampleValid);
        EXPECT_EQ(i + 1, registerReadCount[0xFA]);
        EXPECT_EQ(i + 1, dummyReadCount);
    }
    EXPECT_EQ(0, icp20100SamplesToDiscard);
    EXPECT_EQ(-12345, icp20100RawPressure);
    EXPECT_EQ(23456, icp20100RawTemperature);
}

TEST(baroIcp20100Test, EmptyOrInvalidFifoDoesNotReadDataOrRestartFilter)
{
    for (const uint8_t fill : { 0x40, 0x11, 0x41, 0x21, 0x10 }) {
        resetSimulatedDevice();
        simulatedRegisters[0xC4] = fill;
        icp20100SampleValid = true;
        icp20100SamplesToDiscard = 3;
        EXPECT_FALSE(runSample());
        EXPECT_FALSE(icp20100SampleValid);
        EXPECT_EQ(3, icp20100SamplesToDiscard);
        EXPECT_EQ(0U, registerReadCount[0xFA]);
        EXPECT_EQ(0U, registerReadCount[0xCD]);
        EXPECT_EQ(1U, dummyReadCount);
    }
}

TEST(baroIcp20100Test, OverflowBeforeFirstFifoByteInvalidatesTheRetainedFrames)
{
    resetSimulatedDevice();
    simulatedRegisters[0xC4] = 0x30;
    overflowBeforeFifoRead = true;
    for (unsigned i = 0; i < 16; i++) {
        EXPECT_EQ(i == 15, runSample());
        EXPECT_FALSE(icp20100SampleValid);
    }
    EXPECT_EQ(0, simulatedRegisters[0xC1]);
    ASSERT_GE(findRegisterWrite(0xC1, 1), 0);
    simulatedRegisters[0xC4] = 1;
    encodeFrame(fifoData, 123, 456);
    ASSERT_TRUE(runSample());
    EXPECT_TRUE(icp20100SampleValid);
    EXPECT_EQ(123, icp20100RawPressure);
}

TEST(baroIcp20100Test, OverflowWithNoRemainingFrameDoesNotDiscardNextSample)
{
    resetSimulatedDevice();
    simulatedRegisters[0xC4] = 1;
    simulatedRegisters[0xC1] = 1;
    ASSERT_TRUE(runSample());
    EXPECT_FALSE(icp20100SampleValid);
    simulatedRegisters[0xC4] = 1;
    ASSERT_TRUE(runSample());
    EXPECT_TRUE(icp20100SampleValid);
}

TEST(baroIcp20100Test, FreshFrameCanArriveBeforeOverflowBacklogIsEmpty)
{
    resetSimulatedDevice();
    simulatedRegisters[0xC4] = 3;
    simulatedRegisters[0xC1] = 1;
    ASSERT_FALSE(runSample()); // Two stale frames remain.
    simulatedRegisters[0xC4] = 3;
    encodeFrame(&fifoData[12], 1234, 5678);
    ASSERT_FALSE(runSample());
    ASSERT_FALSE(runSample());
    ASSERT_TRUE(runSample());
    EXPECT_TRUE(icp20100SampleValid);
    EXPECT_EQ(1234, icp20100RawPressure);
}

TEST(baroIcp20100Test, PartialReadStaysInvalidAfterAnotherDeviceUsesTheBus)
{
    resetSimulatedDevice();
    simulatedRegisters[0xC4] = 1;
    encodeFrame(fifoData, 100, 200);
    fifoBytesToTransfer = 3;
    icp20100SampleValid = true;
    ASSERT_FALSE(runSample());
    EXPECT_EQ(1U, dummyReadCount);
    EXPECT_EQ(0, icp20100SamplesToDiscard);
    extDevice_t other = {};
    uint8_t ignored;
    ASSERT_TRUE(busReadRegisterBuffer(&other, 0x01, &ignored, 1));
    int32_t pressure;
    icp20100Calculate(&pressure, nullptr);
    EXPECT_EQ(0, pressure);

    fifoBytesToTransfer = 6;
    ASSERT_TRUE(runSample());
    EXPECT_TRUE(icp20100SampleValid);
    EXPECT_EQ(100, icp20100RawPressure);
}

TEST(baroIcp20100Test, BusyBusDoesNotStartARead)
{
    resetSimulatedDevice();
    simulatedBusBusy = true;
    EXPECT_FALSE(icp20100ReadUP(&simulatedBaro));
    EXPECT_EQ(0U, transferStartAttempts);
    EXPECT_EQ(0U, registerReadCount[0xC4]);
    EXPECT_EQ(0U, dummyReadCount);
}

TEST(baroIcp20100Test, StatusOrDummyReadFailureDoesNotPublishFrame)
{
    for (const int reg : { 0xC1, 0x00 }) {
        resetSimulatedDevice();
        simulatedRegisters[0xC4] = 1;
        failReadRegister = reg;
        EXPECT_FALSE(runSample());
        EXPECT_FALSE(icp20100SampleValid);
        EXPECT_EQ(1U, registerReadCount[0xFA]);
    }
}

TEST(baroIcp20100Test, FailedOverflowClearCannotPublishRetainedFrames)
{
    resetSimulatedDevice();
    simulatedRegisters[0xC4] = 2;
    simulatedRegisters[0xC1] = 1;
    timeoutWriteRegister = 0xC1;
    timeoutWriteValue = 1;
    EXPECT_FALSE(runSample());
    EXPECT_FALSE(icp20100SampleValid);
    EXPECT_EQ(0, simulatedRegisters[0xC1]); // Write applied before the timeout.
    EXPECT_TRUE(runSample());
    EXPECT_FALSE(icp20100SampleValid);
    simulatedRegisters[0xC4] = 1;
    EXPECT_TRUE(runSample());
    EXPECT_TRUE(icp20100SampleValid);
}

TEST(baroIcp20100Test, PendingTransferYieldsAndPartialResultSurvivesOtherBusTraffic)
{
    resetSimulatedDevice();
    simulatedRegisters[0xC4] = 1;
    ASSERT_FALSE(icp20100ReadUP(&simulatedBaro));
    ASSERT_EQ(0xC4, queued.reg);
    EXPECT_FALSE(icp20100ReadUP(&simulatedBaro)); // IRQ has not run.
    EXPECT_EQ(0U, registerReadCount[0xC4]);
    completeTransfer();
    ASSERT_FALSE(icp20100ReadUP(&simulatedBaro));
    ASSERT_EQ(0xFA, queued.reg);
    fifoBytesToTransfer = 3;
    completeTransfer();
    // A different device completes before the barometer task resumes.
    extDevice_t other{};
    uint8_t ignored;
    ASSERT_TRUE(busReadRegisterBuffer(&other, 1, &ignored, 1));
    ASSERT_FALSE(simulatedBusError);
    ASSERT_FALSE(icp20100ReadUP(&simulatedBaro));
    ASSERT_EQ(0, queued.reg);
    completeTransfer();
    EXPECT_FALSE(icp20100ReadUP(&simulatedBaro));
    EXPECT_FALSE(icp20100SampleValid);
}

TEST(baroIcp20100Test, EachPollQueuesAtMostOneTransferAndWaitsForFinalDummy)
{
    resetSimulatedDevice();
    simulatedRegisters[0xC4] = 1;
    encodeFrame(fifoData, 700, -100);
    for (const uint8_t reg : { 0xC4, 0xFA, 0xC1, 0x00 }) {
        ASSERT_FALSE(icp20100ReadUP(&simulatedBaro));
        ASSERT_NE(nullptr, queued.result);
        ASSERT_EQ(reg, queued.reg);
        EXPECT_EQ(0U, registerReadCount[reg]);
        EXPECT_FALSE(icp20100SampleValid);
        completeTransfer();
    }
    // Another device owns the bus while the final result waits for the task.
    simulatedBusBusy = true;
    EXPECT_FALSE(icp20100ReadUP(&simulatedBaro));
    EXPECT_FALSE(icp20100SampleValid);
    simulatedBusBusy = false;
    EXPECT_TRUE(icp20100ReadUP(&simulatedBaro));
    EXPECT_TRUE(icp20100SampleValid);
    EXPECT_EQ(700, icp20100RawPressure);
    EXPECT_EQ(nullptr, queued.result);
}

TEST(baroIcp20100Test, OtpFailureDisablesOtpRelocksAndReturnsStandby)
{
    resetSimulatedDevice();
    const extDevice_t dev = {};
    failReadRegister = 0xB8;

    EXPECT_FALSE(icp20100LoadOtpTrim(&dev, 0x00));
    EXPECT_GE(findRegisterWrite(0xAC, 0x00), 0);
    EXPECT_GE(findRegisterWrite(0xBE, 0x00), 0);
    EXPECT_GE(findRegisterWrite(0xC0, 0x00), 0);
    EXPECT_GE(dummyReadCount, 1U);
}

TEST(baroIcp20100Test, OtpBusyTimeoutRunsFullCleanup)
{
    resetSimulatedDevice();
    const extDevice_t dev = {};
    simulatedRegisters[0xB9] = 0x01;
    registerReadTimeUs = 1000;

    EXPECT_FALSE(icp20100LoadOtpTrim(&dev, 0x00));
    EXPECT_EQ(10U, registerReadCount[0xB9]);
    EXPECT_GE(findRegisterWrite(0xAC, 0x00), 0);
    EXPECT_GE(findRegisterWrite(0xBE, 0x00), 0);
    EXPECT_GE(findRegisterWrite(0xC0, 0x00), 0);
    EXPECT_GE(dummyReadCount, 1U);
}

TEST(baroIcp20100Test, ModeSyncTimeoutIncludesBusTimeAcrossClockWrap)
{
    resetSimulatedDevice();
    simulatedRegisters[0x0C] = 0x63;
    simulatedRegisters[0xD3] = 0xB2;
    simulatedRegisters[0xCD] = 0;
    simulatedTimeUs = (timeUs_t)-6000;
    registerReadTimeUs = 1000;

    EXPECT_FALSE(icp20100Detect(&simulatedBaro));
    EXPECT_EQ(10U, registerReadCount[0xCD]);
    EXPECT_EQ(0U, registeredDeviceCount);
}

TEST(baroIcp20100Test, OtpEnableOrUnlockAppliedBeforeTimeoutIsUndone)
{
    const registerWrite_t writes[] = { { 0xAC, 0x03 }, { 0xBE, 0x1F } };
    for (const auto &write : writes) {
        resetSimulatedDevice();
        timeoutWriteRegister = write.reg;
        timeoutWriteValue = write.value;
        ASSERT_FALSE(icp20100LoadOtpTrim(&simulatedBaro.dev, 0x00));
        EXPECT_GE(findRegisterWrite(write.reg, write.value), 0);
        EXPECT_EQ(0, simulatedRegisters[0xAC]);
        EXPECT_EQ(0, simulatedRegisters[0xBE]);
        EXPECT_EQ(0, simulatedRegisters[0xBC]);
        EXPECT_EQ(0, simulatedRegisters[0xC0]);
        EXPECT_EQ(0xF0, simulatedRegisters[0xBF]);
    }
}

TEST(baroIcp20100Test, FailedResetPulseReleasesResetBeforeDisablingOtp)
{
    for (const uint8_t value : { 0x81, 0x01 }) {
        resetSimulatedDevice();
        simulatedRegisters[0xBC] = 0x01;
        timeoutWriteRegister = 0xBC;
        timeoutWriteValue = value;
        ASSERT_FALSE(icp20100LoadOtpTrim(&simulatedBaro.dev, 0x00));
        const int reset = findRegisterWrite(0xBC, 0x81);
        ASSERT_GE(reset, 0);
        int release = findRegisterWrite(0xBC, 0x01, reset + 1);
        ASSERT_GT(release, reset);
        if (value == 0x01) {
            // The normal release timed out. Cleanup must issue another write.
            const int retry = findRegisterWrite(0xBC, 0x01, release + 1);
            ASSERT_GT(retry, release);
            release = retry;
        }
        EXPECT_LT(release, findRegisterWrite(0xAC, 0));
        EXPECT_EQ(0x01, simulatedRegisters[0xBC]);
        EXPECT_EQ(0, simulatedRegisters[0xBE]);
        EXPECT_EQ(0xF0, simulatedRegisters[0xBF]);
    }
}

extern "C" {

timeUs_t micros(void) { return simulatedTimeUs; }
void delay(timeMs_t ms) { simulatedTimeUs += ms * 1000; }
void delayMicroseconds(timeUs_t us) { simulatedTimeUs += us; }

bool busBusy(const extDevice_t *, bool *error)
{
    if (error) {
        *error = simulatedBusError;
    }
    return simulatedBusBusy;
}

bool busReadRegisterBuffer(const extDevice_t *, uint8_t reg, uint8_t *data, uint8_t length)
{
    simulatedTimeUs += registerReadTimeUs;
    if (reg == 0xFA) {
        if (length != 6 || !(simulatedRegisters[0xC4] & 0x1F)) {
            return false;
        }
        registerReadCount[reg]++;
        if (overflowBeforeFifoRead) {
            simulatedRegisters[0xC1] |= 1;
            overflowBeforeFifoRead = false;
        }
        memcpy(data, fifoData, fifoBytesToTransfer);
        simulatedBusError = fifoBytesToTransfer != length;
        if (simulatedBusError) {
            return false;
        }
        memmove(fifoData, fifoData + 6, sizeof(fifoData) - 6);
        const uint8_t remaining = (simulatedRegisters[0xC4] & 0x1F) - 1;
        simulatedRegisters[0xC4] = remaining ? remaining : 0x40;
        return true;
    }
    if (length != 1) {
        return false;
    }

    if (reg == failReadRegister || (reg == 0 && failContinuousDummyRead && simulatedRegisters[0xC0] == 0x48)) {
        return false;
    }
    registerReadCount[reg]++;
    simulatedBusError = false;
    if (reg == 0x00) {
        dummyReadCount++;
    }

    if (reg == 0xB8) {
        switch (simulatedRegisters[0xB5]) {
        case 0xF8:
            *data = 0x2A;
            break;
        case 0xF9:
            *data = 0x05;
            break;
        case 0xFA:
            *data = 0x55;
            break;
        default:
            return false;
        }
    } else {
        *data = simulatedRegisters[reg];
    }
    return true;
}

bool busWriteRegister(const extDevice_t *, uint8_t reg, uint8_t value)
{
    if (registerWriteCount < ARRAYLEN(registerWrites)) {
        registerWrites[registerWriteCount++] = { reg, value };
    }
    if (reg == 0xC1) {
        simulatedRegisters[reg] &= ~value; // Interrupt status is write-one-to-clear.
    } else {
        simulatedRegisters[reg] = value;
    }
    return !(reg == timeoutWriteRegister && value == timeoutWriteValue);
}

void busDeviceRegister(const extDevice_t *) { registeredDeviceCount++; }

bool i2cStartRegisterTransfer(i2cDevice_e, uint8_t, uint8_t reg, bool read, uint8_t *data,
    uint8_t length, volatile i2cTransferResult_e *result)
{
    transferStartAttempts++;
    EXPECT_EQ(nullptr, queued.result);
    if (queued.result || simulatedBusBusy) {
        return false;
    }
    *result = I2C_TRANSFER_PENDING;
    queued = { result, data, reg, length, read };
    simulatedBusBusy = true;
    return true;
}

}
