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
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include "gtest/gtest.h"
extern "C" {
#include "platform.h"
#include "drivers/accgyro/accgyro_spi_bmi088.h"
#include "drivers/accgyro/accgyro_spi_icm456xx.h"
#include "io/beeper.h"
#include "pg/gyrodev.h"
#include "sensors/acceleration_init.h"
#include "sensors/gyro_init.h"

acc_t acc;
gyroDeviceConfig_t gyroDeviceConfig_SystemArray[MAX_GYRODEV_COUNT];
uint8_t detectedSensors[SENSOR_INDEX_COUNT];
static gyroDev_t slots[2];
static bool accDiePresent;
static unsigned bmiProbes;

gyroDev_t *gyroActiveDev(void) { return &slots[0]; }
int firstEnabledGyro(void) { return 0; }
gyroDev_t *gyroDevByHardware(gyroHardware_e hardware, int *index)
{
    *index = slots[1].gyroHardware == hardware ? 1 : -1;
    return *index == 1 ? &slots[1] : nullptr;
}
static void initAcc(accDev_t *dev) { dev->acc_1G = 2048; }
bool icm456xxSpiAccDetect(accDev_t *dev)
{
    if (dev->mpuDetectionResult.sensor != ICM_45686_SPI) {
        return false;
    }
    dev->initFn = initAcc;
    return true;
}
bool bmi088SpiAccDetect(accDev_t *dev)
{
    bmiProbes++;
    if (dev->mpuDetectionResult.sensor != BMI_088_SPI || !accDiePresent) {
        return false;
    }
    dev->initFn = initAcc;
    return true;
}

void sensorsSet(uint32_t) {}
void saveConfigAndNotify(void) {}
void beeper(beeperMode_e) {}
uint16_t InflightcalibratingA;
bool AccInflightCalibrationMeasurementDone, AccInflightCalibrationSavetoEEProm, AccInflightCalibrationActive;
}

class AccSource : public ::testing::Test {
protected:
    void SetUp() override
    {
        slots[0].gyroHardware = GYRO_ICM45686;
        slots[0].mpuDetectionResult.sensor = ICM_45686_SPI;
        slots[0].accSampleRateHz = 800;
        slots[1].gyroHardware = GYRO_BMI088;
        slots[1].mpuDetectionResult.sensor = BMI_088_SPI;
        slots[1].accSampleRateHz = 1600;
        gyroDeviceConfigMutable(0)->alignment = CW90_DEG;
        gyroDeviceConfigMutable(1)->alignment = CW180_DEG;
        gyroDeviceConfigMutable(0)->customAlignment.yaw = 900;
        gyroDeviceConfigMutable(1)->customAlignment.yaw = 1800;
        accelerometerConfigMutable()->acc_hardware = ACC_BMI088;
        accDiePresent = true;
        bmiProbes = 0;
    }

    void checkSource(int index, accelerationSensor_e sensor)
    {
        ASSERT_TRUE(accInit(400));
        EXPECT_EQ(sensor, detectedSensors[SENSOR_INDEX_ACC]);
        EXPECT_EQ(&slots[index], acc.dev.gyro);
        EXPECT_EQ(gyroDeviceConfig(index)->alignment, acc.dev.accAlign);
        matrix33_t expected;
        buildRotationMatrixFromAngles(&expected, &gyroDeviceConfig(index)->customAlignment);
        EXPECT_FLOAT_EQ(expected.m[0][0], acc.dev.rotationMatrix.m[0][0]);
        EXPECT_EQ(slots[index].accSampleRateHz, acc.sampleRateHz);
    }
};

TEST_F(AccSource, SelectsSecondSlotWhenExplicitlyRequested)
{
    checkSource(1, ACC_BMI088);
    EXPECT_EQ(1u, bmiProbes);
}

TEST_F(AccSource, MissingBmiGyroFallsBackToActiveSlot)
{
    slots[1].gyroHardware = GYRO_NONE;
    checkSource(0, ACC_ICM45686);
    EXPECT_EQ(0u, bmiProbes);
}

TEST_F(AccSource, MissingBmiAccDieFallsBackToActiveSlot)
{
    accDiePresent = false;
    checkSource(0, ACC_ICM45686);
    EXPECT_EQ(1u, bmiProbes);
}

TEST_F(AccSource, AutomaticSelectionKeepsActiveImu)
{
    accelerometerConfigMutable()->acc_hardware = ACC_DEFAULT;
    checkSource(0, ACC_ICM45686);
    EXPECT_EQ(0u, bmiProbes);
}
