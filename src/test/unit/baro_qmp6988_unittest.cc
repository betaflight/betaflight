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
#include "target.h"
#include "drivers/barometer/barometer.h"
#include "drivers/barometer/barometer_qmp6988.h"
#include "drivers/bus.h"

typedef struct qmp6988_calib_param_s {
    float Coe_a0;
    float Coe_a1;
    float Coe_a2;
    float Coe_b00;
    float Coe_bt1;
    float Coe_bt2;
    float Coe_bp1;
    float Coe_b11;
    float Coe_bp2;
    float Coe_b12;
    float Coe_b21;
    float Coe_bp3;
} qmp6988_calib_param_t;

extern qmp6988_calib_param_t qmp6988_cal;

} // extern "C"

#include "unittest_macros.h"
#include "gtest/gtest.h"

#define CHIP_ID_REG 0xD1
#define CHIP_ID     0x5C
#define OTP_REG     0xA0
#define OTP_SIZE    25

static uint8_t otp[OTP_SIZE];

// Coefficient = A + S * word / 32767 (QMP6988 datasheet, section 4.3)
static const struct {
    const char *name;
    uint8_t offset;
    int16_t word;
    double a;
    double s;
    const float *coefficient;
} words[] = {
    { "bt1",  2,  -1000,  1.00E-01, 9.10E-02, &qmp6988_cal.Coe_bt1 },
    { "bt2",  4, -12345,  1.20E-08, 1.20E-06, &qmp6988_cal.Coe_bt2 },
    { "bp1",  6,     -1,  3.30E-02, 1.90E-02, &qmp6988_cal.Coe_bp1 },
    { "b11",  8,  -2000,  2.10E-07, 1.40E-07, &qmp6988_cal.Coe_b11 },
    { "bp2", 10, -20000, -6.30E-10, 3.50E-10, &qmp6988_cal.Coe_bp2 },
    { "b12", 12,   -300,  2.90E-13, 7.60E-13, &qmp6988_cal.Coe_b12 },
    { "b21", 14, -32767,  2.10E-15, 1.20E-14, &qmp6988_cal.Coe_b21 },
    { "bp3", 16, -32768,  1.30E-16, 7.90E-17, &qmp6988_cal.Coe_bp3 },
    { "a1",  20,  -4321, -6.30E-03, 4.30E-04, &qmp6988_cal.Coe_a1 },
    { "a2",  22,   -150, -1.90E-11, 1.20E-10, &qmp6988_cal.Coe_a2 },
};

TEST(baroQmp6988Test, TestSignedOtpWords)
{
    // given
    for (const auto &w : words) {
        otp[w.offset] = (uint16_t)w.word >> 8;
        otp[w.offset + 1] = (uint16_t)w.word & 0xFF;
    }
    busDevice_t bus = {};
    baroDev_t baro = {};
    bus.busType = BUS_TYPE_I2C;
    baro.dev.bus = &bus;

    // when
    ASSERT_TRUE(qmp6988Detect(&baro));

    // then each coefficient gives its own word back
    for (const auto &w : words) {
        EXPECT_NEAR(w.word, (*w.coefficient - w.a) / w.s * 32767, 0.5) << w.name;
    }
}

// STUBS

extern "C" {

void delay(uint32_t) {}

bool busBusy(const extDevice_t*, bool*) {return false;}
bool busReadRegisterBuffer(const extDevice_t*, uint8_t reg, uint8_t *data, uint8_t length)
{
    if (reg == CHIP_ID_REG && length == 1) {
        data[0] = CHIP_ID;
    } else if (reg == OTP_REG && length == OTP_SIZE) {
        memcpy(data, otp, OTP_SIZE);
    }
    return true;
}
bool busReadRegisterBufferStart(const extDevice_t*, uint8_t, uint8_t*, uint8_t) {return true;}
bool busWriteRegister(const extDevice_t*, uint8_t, uint8_t) {return true;}
void busDeviceRegister(const extDevice_t*) {}

} // extern "C"
