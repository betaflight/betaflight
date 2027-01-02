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
#include <vector>

extern "C" {

#include "platform.h"
#include "drivers/bus.h"
#include "drivers/rangefinder/rangefinder.h"
#include "drivers/rangefinder/rangefinder_vl53l0x.h"

}

#include "unittest_macros.h"
#include "gtest/gtest.h"

namespace {

constexpr uint8_t VL53L0X_ADDR_DEFAULT = 0x29;
constexpr uint8_t VL53L0X_ADDR_CUSTOM = 0x30;
constexpr uint8_t VL53L0X_REG_SYSRANGE_START = 0x00;
constexpr uint8_t VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR = 0x0B;
constexpr uint8_t VL53L0X_REG_RESULT_INTERRUPT_STATUS = 0x13;
constexpr uint8_t VL53L0X_REG_RESULT_RANGE_STATUS = 0x14;
constexpr uint8_t VL53L0X_REG_RESULT_RANGE_MM = 0x1E;
constexpr uint8_t VL53L0X_REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE = 0x44;
constexpr uint8_t VL53L0X_REG_MSRC_CONFIG_CONTROL = 0x60;
constexpr uint8_t VL53L0X_REG_SOFT_RESET_GO2_SOFT_RESET_N = 0xBF;
constexpr uint8_t VL53L0X_REG_IDENTIFICATION_MODEL_ID = 0xC0;
constexpr uint8_t VL53L0X_MODEL_ID = 0xEE;
constexpr uint8_t VL53L0X_RANGE_STATUS_VALID = 11;
constexpr uint8_t VL53L0X_SYSRANGE_MODE_BACKTOBACK = 0x02;

struct WriteOp {
    uint8_t reg;
    uint8_t data;
};

struct MockSensor {
    uint8_t regs[256];
    uint8_t currentPage;
    bool busy;
    bool busyError;
    bool failReads;
    bool failWrites;
    int failReadsRemaining;
    int failReadOnReg;
    int failWriteAfterCount;
    int readCalls;
    int writeCalls;
    int registerCalls;
    int delayCalls;
    uint32_t nowMs;
    bool autoAdvanceMillisOnInterruptPoll;
    bool calibrationReady;
    uint8_t lastReadAddress;
    std::vector<WriteOp> writes;
};

MockSensor mock;

void resetMock(void)
{
    memset(mock.regs, 0, sizeof(mock.regs));
    mock.regs[VL53L0X_REG_IDENTIFICATION_MODEL_ID] = VL53L0X_MODEL_ID;
    // Defaults so getSequenceStepTimeouts/getMeasurementTimingBudget produce valid non-zero values
    mock.regs[0x01] = 0xE8; // SYSTEM_SEQUENCE_CONFIG
    mock.regs[0x46] = 0x25; // MSRC_CONFIG_TIMEOUT_MACROP
    mock.regs[0x50] = 0x06; // PRE_RANGE_CONFIG_VCSEL_PERIOD (14 PCLKs)
    mock.regs[0x51] = 0x00; // PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI
    mock.regs[0x52] = 0x96; // PRE_RANGE_CONFIG_TIMEOUT_MACROP_LO
    mock.regs[0x70] = 0x04; // FINAL_RANGE_CONFIG_VCSEL_PERIOD (10 PCLKs)
    mock.regs[0x71] = 0x01; // FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI
    mock.regs[0x72] = 0xFE; // FINAL_RANGE_CONFIG_TIMEOUT_MACROP_LO
    mock.regs[0xB0] = 0xFF; // SPAD map bytes
    mock.regs[0xB1] = 0xFF;
    mock.regs[0xB2] = 0xFF;
    mock.regs[0xB3] = 0xFF;
    mock.regs[0xB4] = 0xFF;
    mock.regs[0xB5] = 0xFF;

    mock.currentPage = 0;
    mock.busy = false;
    mock.busyError = false;
    mock.failReads = false;
    mock.failWrites = false;
    mock.failReadsRemaining = 0;
    mock.failReadOnReg = -1;
    mock.failWriteAfterCount = -1;
    mock.readCalls = 0;
    mock.writeCalls = 0;
    mock.registerCalls = 0;
    mock.delayCalls = 0;
    mock.nowMs = 1000;
    mock.autoAdvanceMillisOnInterruptPoll = false;
    mock.calibrationReady = true;
    mock.lastReadAddress = 0;
    mock.writes.clear();
}

void initRangefinderDev(rangefinderDev_t *rf, busDevice_t *bus, uint8_t address)
{
    memset(rf, 0, sizeof(*rf));
    memset(bus, 0, sizeof(*bus));
    bus->busType = BUS_TYPE_I2C;
    rf->dev.bus = bus;
    rf->dev.busType_u.i2c.address = address;
}

void setMeasurementSample(uint8_t interruptStatus, uint8_t rangeStatusCode, uint16_t distanceMm)
{
    mock.regs[VL53L0X_REG_RESULT_INTERRUPT_STATUS] = interruptStatus;
    mock.regs[VL53L0X_REG_RESULT_RANGE_STATUS] = (uint8_t)(rangeStatusCode << 3);
    mock.regs[VL53L0X_REG_RESULT_RANGE_MM] = (uint8_t)((distanceMm >> 8) & 0xFF);
    mock.regs[VL53L0X_REG_RESULT_RANGE_MM + 1] = (uint8_t)(distanceMm & 0xFF);
}

void runUpdateCycle(rangefinderDev_t *rf)
{
    // 4-step non-blocking state machine: check int -> read status -> read range -> publish & clear int
    for (int i = 0; i < 4; i++) {
        rf->update(rf);
    }
}

class Vl53l0xTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        resetMock();
    }
};

TEST_F(Vl53l0xTest, DetectFailsWhenBusIsNull)
{
    rangefinderDev_t rf;
    memset(&rf, 0, sizeof(rf));

    EXPECT_FALSE(vl53l0xDetect(&rf));
    EXPECT_EQ(0, mock.registerCalls);
}

TEST_F(Vl53l0xTest, DetectFailsWhenBusIsNotI2C)
{
    rangefinderDev_t rf;
    busDevice_t bus;
    initRangefinderDev(&rf, &bus, 0);
    bus.busType = BUS_TYPE_SPI;

    EXPECT_FALSE(vl53l0xDetect(&rf));
    EXPECT_EQ(0, mock.registerCalls);
}

TEST_F(Vl53l0xTest, DetectAppliesDefaultAddressAndPopulatesDevice)
{
    rangefinderDev_t rf;
    busDevice_t bus;
    initRangefinderDev(&rf, &bus, 0);

    ASSERT_TRUE(vl53l0xDetect(&rf));
    EXPECT_EQ(VL53L0X_ADDR_DEFAULT, rf.dev.busType_u.i2c.address);
    EXPECT_EQ(VL53L0X_ADDR_DEFAULT, mock.lastReadAddress);
    EXPECT_EQ(1, mock.registerCalls);
    EXPECT_EQ(0, mock.delayCalls);
    EXPECT_EQ(RANGEFINDER_VL53L0X_TASK_PERIOD_MS, rf.delayMs);
    EXPECT_EQ(200, rf.maxRangeCm);
    EXPECT_EQ(900, rf.detectionConeDeciDegrees);
    EXPECT_EQ(900, rf.detectionConeExtendedDeciDegrees);
    EXPECT_NE(nullptr, rf.init);
    EXPECT_NE(nullptr, rf.update);
    EXPECT_NE(nullptr, rf.read);
}

TEST_F(Vl53l0xTest, DetectPreservesCustomAddress)
{
    rangefinderDev_t rf;
    busDevice_t bus;
    initRangefinderDev(&rf, &bus, VL53L0X_ADDR_CUSTOM);

    ASSERT_TRUE(vl53l0xDetect(&rf));
    EXPECT_EQ(VL53L0X_ADDR_CUSTOM, rf.dev.busType_u.i2c.address);
    EXPECT_EQ(VL53L0X_ADDR_CUSTOM, mock.lastReadAddress);
}

TEST_F(Vl53l0xTest, DetectRestoresZeroAddressOnWrongModelId)
{
    rangefinderDev_t rf;
    busDevice_t bus;
    initRangefinderDev(&rf, &bus, 0);
    mock.regs[VL53L0X_REG_IDENTIFICATION_MODEL_ID] = 0xEA; // VL53L1X, not VL53L0X

    EXPECT_FALSE(vl53l0xDetect(&rf));
    EXPECT_EQ(0, rf.dev.busType_u.i2c.address);
    EXPECT_EQ(0, mock.registerCalls);
}

TEST_F(Vl53l0xTest, DetectSucceedsOnRetryAfterBootDelay)
{
    rangefinderDev_t rf;
    busDevice_t bus;
    initRangefinderDev(&rf, &bus, 0);
    mock.failReadsRemaining = 2;

    ASSERT_TRUE(vl53l0xDetect(&rf));
    EXPECT_EQ(2, mock.delayCalls);
    EXPECT_EQ(1, mock.registerCalls);
}

TEST_F(Vl53l0xTest, InitSucceedsAndStartsContinuousBackToBackRanging)
{
    rangefinderDev_t rf;
    busDevice_t bus;
    initRangefinderDev(&rf, &bus, 0);
    ASSERT_TRUE(vl53l0xDetect(&rf));

    rf.init(&rf);

    EXPECT_EQ(RANGEFINDER_NO_NEW_DATA, rf.read(&rf));

    bool sawPageSelectWrite = false;
    for (const auto &w : mock.writes) {
        if (w.reg == 0xFF) {
            sawPageSelectWrite = true;
            break;
        }
    }
    EXPECT_TRUE(sawPageSelectWrite);
    ASSERT_FALSE(mock.writes.empty());
    EXPECT_EQ(VL53L0X_REG_SYSRANGE_START, mock.writes.back().reg);
    EXPECT_EQ(VL53L0X_SYSRANGE_MODE_BACKTOBACK, mock.writes.back().data);
    // Long-range profile: 0.1 MCPS (13 in Q9.7) and MSRC/pre-range signal rate checks disabled
    EXPECT_EQ(0x00, mock.regs[VL53L0X_REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE]);
    EXPECT_EQ(13, mock.regs[VL53L0X_REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE + 1]);
    EXPECT_EQ(0x12, mock.regs[VL53L0X_REG_MSRC_CONFIG_CONTROL] & 0x12);
}

TEST_F(Vl53l0xTest, InitFailsCleanlyOnWriteError)
{
    rangefinderDev_t rf;
    busDevice_t bus;
    initRangefinderDev(&rf, &bus, 0);
    ASSERT_TRUE(vl53l0xDetect(&rf));

    mock.failWriteAfterCount = 5;
    rf.init(&rf);

    EXPECT_EQ(RANGEFINDER_HARDWARE_FAILURE, rf.read(&rf));
}

TEST_F(Vl53l0xTest, InitFailsCleanlyOnCalibrationTimeout)
{
    rangefinderDev_t rf;
    busDevice_t bus;
    initRangefinderDev(&rf, &bus, 0);
    ASSERT_TRUE(vl53l0xDetect(&rf));

    mock.calibrationReady = false;
    mock.autoAdvanceMillisOnInterruptPoll = true;
    rf.init(&rf);

    EXPECT_EQ(RANGEFINDER_HARDWARE_FAILURE, rf.read(&rf));
}

TEST_F(Vl53l0xTest, UpdateSkipsTransferWhenBusIsBusy)
{
    rangefinderDev_t rf;
    busDevice_t bus;
    initRangefinderDev(&rf, &bus, 0);
    ASSERT_TRUE(vl53l0xDetect(&rf));
    rf.init(&rf);

    const int readsBefore = mock.readCalls;
    const int writesBefore = mock.writeCalls;
    mock.busy = true;

    rf.update(&rf);

    EXPECT_EQ(readsBefore, mock.readCalls);
    EXPECT_EQ(writesBefore, mock.writeCalls);
    EXPECT_EQ(RANGEFINDER_NO_NEW_DATA, rf.read(&rf));
}

TEST_F(Vl53l0xTest, UpdateDoesNotClearInterruptWhenNoDataReady)
{
    rangefinderDev_t rf;
    busDevice_t bus;
    initRangefinderDev(&rf, &bus, 0);
    ASSERT_TRUE(vl53l0xDetect(&rf));
    rf.init(&rf);

    mock.regs[VL53L0X_REG_RESULT_INTERRUPT_STATUS] = 0x00;
    const int writesBefore = mock.writeCalls;

    runUpdateCycle(&rf);

    EXPECT_EQ(writesBefore, mock.writeCalls);
    EXPECT_EQ(RANGEFINDER_NO_NEW_DATA, rf.read(&rf));
}

TEST_F(Vl53l0xTest, UpdateReadsValidDistanceAndClearsInterrupt)
{
    rangefinderDev_t rf;
    busDevice_t bus;
    initRangefinderDev(&rf, &bus, 0);
    ASSERT_TRUE(vl53l0xDetect(&rf));
    rf.init(&rf);

    setMeasurementSample(0x04, VL53L0X_RANGE_STATUS_VALID, 1234);
    mock.writes.clear();

    runUpdateCycle(&rf);

    EXPECT_EQ(123, rf.read(&rf));
    EXPECT_EQ(RANGEFINDER_NO_NEW_DATA, rf.read(&rf));
    ASSERT_EQ(1u, mock.writes.size());
    EXPECT_EQ(VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, mock.writes[0].reg);
    EXPECT_EQ(0x01, mock.writes[0].data);
}

TEST_F(Vl53l0xTest, UpdateRejectsInvalidRangeStatusAsOutOfRange)
{
    rangefinderDev_t rf;
    busDevice_t bus;
    initRangefinderDev(&rf, &bus, 0);
    ASSERT_TRUE(vl53l0xDetect(&rf));
    rf.init(&rf);

    // Phase fail (code 6) with a plausible short distance must not be published as valid altitude.
    setMeasurementSample(0x04, 6, 450);

    runUpdateCycle(&rf);

    EXPECT_EQ(RANGEFINDER_OUT_OF_RANGE, rf.read(&rf));
}

TEST_F(Vl53l0xTest, UpdateRejectsRangeErrorInterruptBitAsOutOfRange)
{
    rangefinderDev_t rf;
    busDevice_t bus;
    initRangefinderDev(&rf, &bus, 0);
    ASSERT_TRUE(vl53l0xDetect(&rf));
    rf.init(&rf);

    // Interrupt status bits [4:3] set indicates a range error interrupt.
    setMeasurementSample(0x04 | 0x08, VL53L0X_RANGE_STATUS_VALID, 500);

    runUpdateCycle(&rf);

    EXPECT_EQ(RANGEFINDER_OUT_OF_RANGE, rf.read(&rf));
}

TEST_F(Vl53l0xTest, UpdateClampsDistanceAboveMaxRangeToOutOfRange)
{
    rangefinderDev_t rf;
    busDevice_t bus;
    initRangefinderDev(&rf, &bus, 0);
    ASSERT_TRUE(vl53l0xDetect(&rf));
    rf.init(&rf);

    setMeasurementSample(0x04, VL53L0X_RANGE_STATUS_VALID, 2500);

    runUpdateCycle(&rf);

    EXPECT_EQ(RANGEFINDER_OUT_OF_RANGE, rf.read(&rf));
}

TEST_F(Vl53l0xTest, UpdateReportsHardwareFailureOnResultReadErrorAndRecovers)
{
    rangefinderDev_t rf;
    busDevice_t bus;
    initRangefinderDev(&rf, &bus, 0);
    ASSERT_TRUE(vl53l0xDetect(&rf));
    rf.init(&rf);

    // First deliver a valid sample and consume it
    setMeasurementSample(0x04, VL53L0X_RANGE_STATUS_VALID, 750);
    runUpdateCycle(&rf);
    EXPECT_EQ(75, rf.read(&rf));

    // Now a new sample is ready, but the result status read (0x14) fails.
    // The interrupt must stay uncleared and read must report HW failure.
    setMeasurementSample(0x04, VL53L0X_RANGE_STATUS_VALID, 850);
    mock.failReadOnReg = VL53L0X_REG_RESULT_RANGE_STATUS;
    mock.writes.clear();
    rf.update(&rf); // starts 0x13 read
    rf.update(&rf); // sees 0x13 ready, 0x14 read fails

    EXPECT_TRUE(mock.writes.empty());
    EXPECT_EQ(RANGEFINDER_HARDWARE_FAILURE, rf.read(&rf));

    // Next cycle succeeds (interrupt was kept set) and restores normal reporting
    mock.failReadOnReg = -1;
    runUpdateCycle(&rf);

    EXPECT_EQ(85, rf.read(&rf));
}

TEST_F(Vl53l0xTest, UpdateReportsHardwareFailureOnInterruptReadError)
{
    rangefinderDev_t rf;
    busDevice_t bus;
    initRangefinderDev(&rf, &bus, 0);
    ASSERT_TRUE(vl53l0xDetect(&rf));
    rf.init(&rf);

    mock.failReadOnReg = VL53L0X_REG_RESULT_INTERRUPT_STATUS;
    rf.update(&rf);

    EXPECT_EQ(RANGEFINDER_HARDWARE_FAILURE, rf.read(&rf));
}

TEST_F(Vl53l0xTest, UpdateHandlesAsyncBusErrorAndRecovers)
{
    rangefinderDev_t rf;
    busDevice_t bus;
    initRangefinderDev(&rf, &bus, 0);
    ASSERT_TRUE(vl53l0xDetect(&rf));
    rf.init(&rf);

    setMeasurementSample(0x04, VL53L0X_RANGE_STATUS_VALID, 640);
    rf.update(&rf); // starts 0x13 read

    // Simulate async transfer completing with an I2C bus error
    mock.busyError = true;
    rf.update(&rf);
    EXPECT_EQ(RANGEFINDER_HARDWARE_FAILURE, rf.read(&rf));

    // Next cycle starts a fresh transfer (clearing busyError) and recovers
    runUpdateCycle(&rf);
    EXPECT_EQ(64, rf.read(&rf));
}

} // namespace

extern "C" {

timeMs_t millis(void)
{
    return mock.nowMs;
}

void delay(uint32_t ms)
{
    mock.delayCalls++;
    mock.nowMs += ms;
}

bool busBusy(const extDevice_t *, bool *error)
{
    if (error) {
        *error = mock.busyError;
    }
    return mock.busy;
}

void busDeviceRegister(const extDevice_t *)
{
    mock.registerCalls++;
}

bool busWriteRegister(const extDevice_t *, uint8_t reg, uint8_t data)
{
    mock.busyError = false;
    mock.writeCalls++;
    if (mock.failWrites) {
        return false;
    }
    if (mock.failWriteAfterCount >= 0 && mock.writeCalls > mock.failWriteAfterCount) {
        return false;
    }
    mock.writes.push_back({ reg, data });
    if (reg == 0xFF) {
        mock.currentPage = data;
    } else if (mock.currentPage == 0) {
        mock.regs[reg] = data;
        // Single-shot calibration trigger: make interrupt ready immediately if enabled
        if (reg == VL53L0X_REG_SYSRANGE_START && (data & 0x01)) {
            mock.regs[VL53L0X_REG_RESULT_INTERRUPT_STATUS] = mock.calibrationReady ? 0x04 : 0x00;
        } else if (reg == VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR && data == 0x01) {
            mock.regs[VL53L0X_REG_RESULT_INTERRUPT_STATUS] = 0x00;
        } else if (reg == VL53L0X_REG_SOFT_RESET_GO2_SOFT_RESET_N) {
            mock.regs[VL53L0X_REG_IDENTIFICATION_MODEL_ID] = (data == 0x00) ? 0x00 : VL53L0X_MODEL_ID;
        }
    }
    return true;
}

bool busWriteRegisterStart(const extDevice_t *dev, uint8_t reg, uint8_t data)
{
    return busWriteRegister(dev, reg, data);
}

bool busReadRegisterBuffer(const extDevice_t *dev, uint8_t reg, uint8_t *buf, uint8_t len)
{
    mock.busyError = false;
    mock.readCalls++;
    mock.lastReadAddress = dev->busType_u.i2c.address;

    if (mock.failReads) {
        return false;
    }
    if (mock.failReadsRemaining > 0) {
        mock.failReadsRemaining--;
        return false;
    }
    if (mock.failReadOnReg >= 0 && reg == mock.failReadOnReg) {
        return false;
    }

    if (mock.currentPage == 7 && reg == 0x83 && len == 1) {
        // SPAD info ready flag
        buf[0] = 0x01;
        return true;
    }
    if (mock.currentPage == 7 && reg == 0x92 && len == 1) {
        // SPAD count = 4, aperture = 1
        buf[0] = 0x84;
        return true;
    }
    if (mock.currentPage == 1 && reg == 0x91 && len == 1) {
        // StopVariable
        buf[0] = 0x3C;
        return true;
    }
    if (reg == VL53L0X_REG_RESULT_INTERRUPT_STATUS && mock.autoAdvanceMillisOnInterruptPoll) {
        mock.nowMs += 100;
    }

    if (buf && len > 0) {
        for (uint8_t i = 0; i < len; i++) {
            buf[i] = mock.regs[(uint8_t)(reg + i)];
        }
    }
    return true;
}

bool busReadRegisterBufferStart(const extDevice_t *dev, uint8_t reg, uint8_t *buf, uint8_t len)
{
    return busReadRegisterBuffer(dev, reg, buf, len);
}

} // extern "C"
