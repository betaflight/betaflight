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
#include "gtest/gtest.h"
extern "C" {
#include "platform.h"
#include "drivers/bus_i2c_impl.h"
#include "drivers/time.h"
#include "bus_i2c_ll_mock.h"
void I2C1_EV_IRQHandler(void);
void I2C1_ER_IRQHandler(void);
i2cDevice_t i2cDevice[I2CDEV_COUNT];
static timeUs_t now;
timeUs_t microsISR(void) { return now; }
}

class TrackedI2c : public ::testing::Test {
protected:
    I2C_TypeDef port{};
    i2cHardware_t hardware{};
    uint8_t frame[6]{};
    volatile i2cTransferResult_e result = I2C_TRANSFER_IDLE;
    void SetUp() override
    {
        now = 0;
        hardware.reg = reinterpret_cast<i2cResource_t *>(&port);
        i2cDevice[0] = {};
        i2cDevice[0].reg = hardware.reg;
        i2cDevice[0].hardware = &hardware;
    }
    void event(uint32_t flags) { port.flags = flags; I2C1_EV_IRQHandler(); }
    void startRead()
    {
        ASSERT_TRUE(i2cStartRegisterTransfer(I2CDEV_1, 0x63, 0xFA, true, frame, sizeof(frame), &result));
        EXPECT_EQ(I2C_TRANSFER_PENDING, result);
        event(flag_TXIS);
        EXPECT_EQ(0xFAU, port.tx);
        event(flag_TC);
        EXPECT_EQ(LL_I2C_GENERATE_START_READ, port.direction);
        EXPECT_EQ(sizeof(frame), port.count);
    }
};

TEST_F(TrackedI2c, ReadCompletesOnlyAfterEveryByteAndStop)
{
    startRead();
    for (unsigned i = 0; i < sizeof(frame); i++) {
        port.rx = i + 1;
        event(flag_RXNE);
        EXPECT_EQ(i + 1, frame[i]);
    }
    EXPECT_EQ(I2C_TRANSFER_PENDING, result);
    event(flag_STOP);
    EXPECT_EQ(I2C_TRANSFER_COMPLETE, result);
}

TEST_F(TrackedI2c, PartialReadErrorSurvivesAnotherDeviceWrite)
{
    startRead();
    event(flag_RXNE);
    event(flag_NACK);
    ASSERT_EQ(I2C_TRANSFER_ERROR, result);
    volatile i2cTransferResult_e second = I2C_TRANSFER_IDLE;
    uint8_t value = 0xA5;
    ASSERT_TRUE(i2cStartRegisterTransfer(I2CDEV_1, 0x0E, 0x42, false, &value, 1, &second));
    event(flag_TXIS);
    EXPECT_EQ(0x42U, port.tx);
    event(flag_TXIS);
    EXPECT_EQ(0xA5U, port.tx);
    event(flag_STOP);
    EXPECT_EQ(I2C_TRANSFER_COMPLETE, second);
    EXPECT_EQ(I2C_TRANSFER_ERROR, result);
}

TEST_F(TrackedI2c, PrematureStopAndTimeoutNeverReportSuccess)
{
    startRead();
    event(flag_STOP);
    EXPECT_EQ(I2C_TRANSFER_ERROR, result);
    startRead();
    volatile i2cTransferResult_e other = I2C_TRANSFER_IDLE;
    EXPECT_FALSE(i2cStartRegisterTransfer(I2CDEV_1, 0x0E, 1, true, frame, 1, &other));
    EXPECT_EQ(I2C_TRANSFER_IDLE, other);
    now += I2C_TIMEOUT_US;
    EXPECT_FALSE(i2cBusy(I2CDEV_1, nullptr));
    EXPECT_EQ(I2C_TRANSFER_ERROR, result);
}
