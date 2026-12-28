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
 *
 * =================================================================
 * Substantial part of this driver is derived from the INAV VL53L0X
 * driver and the Pololu VL53L0X library.
 *
 * Copyright (c) 2017 Pololu Corporation. For more information, see
 * https://www.pololu.com/
 *
 * Permission is hereby granted, free of charge, to any person
 * obtaining a copy of this software and associated documentation
 * files (the "Software"), to deal in the Software without
 * restriction, including without limitation the rights to use,
 * copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following
 * conditions:
 *
 * The above copyright notice and this permission notice shall be
 * included in all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
 * EXPRESS OR IMPLIED WARRANTIES, INCLUDING BUT NOT LIMITED TO THE
 * WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE
 * AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT
 * HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY,
 * WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
 * OTHER DEALINGS IN THE SOFTWARE.
 *
 * =================================================================
 * Most of the functionality is based on the VL53L0X API provided by
 * STMicroelectronics (STSW-IMG005), API user manual (UM2039), and
 * the VL53L0X datasheet (DS11555).
 *
 * Copyright (c) 2016, STMicroelectronics International N.V.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or
 * without modification, are permitted provided that the following
 * conditions are met:
 * - Redistributions of source code must retain the above copyright
 *   notice, this list of conditions and the following disclaimer.
 * - Redistributions in binary form must reproduce the above
 *   copyright notice, this list of conditions and the following
 *   disclaimer in the documentation and/or other materials provided
 *   with the distribution.
 * - Neither the name of STMicroelectronics nor the names of its
 *   contributors may be used to endorse or promote products derived
 *   from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND
 * CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
 * INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE, AND
 * NON-INFRINGEMENT OF INTELLECTUAL PROPERTY RIGHTS ARE DISCLAIMED.
 * IN NO EVENT SHALL STMICROELECTRONICS INTERNATIONAL N.V. BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT
 * OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF
 * LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE
 * USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH
 * DAMAGE.
 */

#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

#if defined(USE_RANGEFINDER) && defined(USE_RANGEFINDER_VL53L0X) && defined(USE_I2C)

#include "common/time.h"
#include "common/utils.h"

#include "drivers/bus.h"
#include "drivers/time.h"

#include "drivers/rangefinder/rangefinder.h"
#include "drivers/rangefinder/rangefinder_vl53l0x.h"

// Device identity and limits (VL53L0X datasheet DS11555)
#define VL53L0X_I2C_ADDR                                0x29 // Default 7-bit I2C address (8-bit 0x52/0x53)
#define VL53L0X_MODEL_ID                                0xEE // Reference register 0xC0 value (DS11555 Table 10)
#define VL53L0X_MAX_RANGE_CM                            200  // Maximum range in long-range mode (DS11555: 2 m)
#define VL53L0X_DETECTION_CONE_DECIDEGREES              900  // 45 deg max tilt, matching other Betaflight laser rangefinders

// Boot and calibration timeouts (DS11555 max t_boot is 1.2 ms; retries tolerate slow power rails)
#define VL53L0X_DETECT_RETRIES                          5
#define VL53L0X_DETECT_RETRY_DELAY_MS                   10
#define VL53L0X_INIT_TIMEOUT_MS                         500

// Long-range profile parameters (STSW-IMG005 vl53l0x_SingleRanging_Long_Range_Example.c and Pololu/INAV)
#define VL53L0X_TIMING_BUDGET_US                        33000 // 33 ms timing budget (~30 Hz)
#define VL53L0X_MIN_TIMING_BUDGET_US                    20000 // Minimum supported timing budget (STSW-IMG005)
#define VL53L0X_SIGNAL_RATE_LIMIT_Q9_7                  32    // 0.25 MCPS default limit in Q9.7 fixed point (0.25 * 128)
#define VL53L0X_LONG_RANGE_SIGNAL_RATE_LIMIT_Q9_7       13    // 0.1 MCPS long-range limit in Q9.7 fixed point (0.1 * 128)
#define VL53L0X_VCSEL_PRE_RANGE_PCLKS                   18    // Long-range pre-range VCSEL pulse period
#define VL53L0X_VCSEL_FINAL_RANGE_PCLKS                 14    // Long-range final-range VCSEL pulse period

// Registers (STSW-IMG005 vl53l0x_device.h, unless noted otherwise)
#define VL53L0X_REG_SYSRANGE_START                      0x00
#define VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG              0x01
#define VL53L0X_REG_SYSTEM_INTERRUPT_CONFIG_GPIO        0x0A
#define VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR              0x0B
#define VL53L0X_REG_RESULT_INTERRUPT_STATUS             0x13
#define VL53L0X_REG_RESULT_RANGE_STATUS                 0x14
#define VL53L0X_REG_RESULT_RANGE_MM                     0x1E // RESULT_RANGE_STATUS + 10 (uint16_t big-endian mm)

#define VL53L0X_REG_ALGO_PHASECAL_LIM                   0x30 // page 1 (0x130)
#define VL53L0X_REG_ALGO_PHASECAL_CONFIG_TIMEOUT        0x30
#define VL53L0X_REG_GLOBAL_CONFIG_VCSEL_WIDTH           0x32
#define VL53L0X_REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE   0x44
#define VL53L0X_REG_MSRC_CONFIG_TIMEOUT_MACROP          0x46
#define VL53L0X_REG_FINAL_RANGE_CONFIG_VALID_PHASE_LOW  0x47
#define VL53L0X_REG_FINAL_RANGE_CONFIG_VALID_PHASE_HIGH 0x48
#define VL53L0X_REG_DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD 0x4E // page 1 (0x14E)
#define VL53L0X_REG_DYNAMIC_SPAD_REF_EN_START_OFFSET    0x4F // page 1 (0x14F)
#define VL53L0X_REG_PRE_RANGE_CONFIG_VCSEL_PERIOD       0x50
#define VL53L0X_REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI  0x51
#define VL53L0X_REG_PRE_RANGE_CONFIG_VALID_PHASE_LOW    0x56
#define VL53L0X_REG_PRE_RANGE_CONFIG_VALID_PHASE_HIGH   0x57
#define VL53L0X_REG_MSRC_CONFIG_CONTROL                 0x60
#define VL53L0X_REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD     0x70
#define VL53L0X_REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI 0x71
#define VL53L0X_REG_POWER_MANAGEMENT_GO1_POWER_FORCE    0x80
#define VL53L0X_REG_GPIO_HV_MUX_ACTIVE_HIGH             0x84
#define VL53L0X_REG_I2C_STANDARD_MODE                   0x88 // STSW-IMG005 VL53L0X_DataInit()
#define VL53L0X_REG_VHV_CONFIG_PAD_SCL_SDA_EXTSUP_HV    0x89
#define VL53L0X_REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0    0xB0
#define VL53L0X_REG_GLOBAL_CONFIG_REF_EN_START_SELECT   0xB6
#define VL53L0X_REG_SOFT_RESET_GO2_SOFT_RESET_N         0xBF
#define VL53L0X_REG_IDENTIFICATION_MODEL_ID             0xC0
#define VL53L0X_REG_PAGE_SELECT                         0xFF // Internal register bank select (STSW-IMG005 vl53l0x_tuning.h)

// Ranging modes written to SYSRANGE_START (STSW-IMG005 vl53l0x_device.h)
#define VL53L0X_SYSRANGE_MODE_START_STOP                0x01 // VL53L0X_REG_SYSRANGE_MODE_START_STOP
#define VL53L0X_SYSRANGE_MODE_BACKTOBACK                0x02 // VL53L0X_REG_SYSRANGE_MODE_BACKTOBACK

// Sequence step bitmasks written to SYSTEM_SEQUENCE_CONFIG (STSW-IMG005 / Pololu)
#define VL53L0X_SEQUENCE_VHV_CALIBRATION                0x01 // VHV calibration step only
#define VL53L0X_SEQUENCE_PHASE_CALIBRATION              0x02 // Phase calibration step only
#define VL53L0X_SEQUENCE_DEFAULT_ENABLED                0xE8 // DSS (bit 3) + Pre-range (bit 6) + Final-range (bit 7)
#define VL53L0X_SEQUENCE_ALL_ENABLED                    0xFF // Enable all steps before SPAD/tuning init

// Interrupt and result status bitfields (STSW-IMG005 vl53l0x_device.h, vl53l0x_api.c, vl53l0x_api_core.c)
#define VL53L0X_INTERRUPT_GPIO_NEW_SAMPLE_READY         0x04 // VL53L0X_REG_SYSTEM_INTERRUPT_GPIO_NEW_SAMPLE_READY
#define VL53L0X_INTERRUPT_CLEAR                         0x01 // Clear pending interrupt in SYSTEM_INTERRUPT_CLEAR
#define VL53L0X_INTERRUPT_STATUS_MASK                   0x07 // Interrupt status bits in RESULT_INTERRUPT_STATUS (VL53L0X_GetInterruptMaskStatus)
#define VL53L0X_INTERRUPT_RANGE_ERROR_MASK              0x18 // Range error bits in RESULT_INTERRUPT_STATUS (VL53L0X_GetInterruptMaskStatus)

#define VL53L0X_RANGE_STATUS_MASK                       0x78 // DeviceRangeStatusInternal bits [6:3] (VL53L0X_get_pal_range_status)
#define VL53L0X_RANGE_STATUS_SHIFT                      3
#define VL53L0X_RANGE_STATUS_VALID                      11   // VL53L0X_DEVICEERROR_RANGECOMPLETE (vl53l0x_device.h)

// Reference SPAD array geometry (STSW-IMG005 / Pololu VL53L0X_set_reference_spads)
#define VL53L0X_SPAD_MAP_SIZE                           6    // SPAD_ENABLES_REF_0..5 (6 bytes = 48 bits)
#define VL53L0X_SPAD_COUNT_TOTAL                        48
#define VL53L0X_SPAD_FIRST_APERTURE                     12   // Aperture SPADs start at index 12

// Timing budget step overheads in microseconds (STSW-IMG005 vl53l0x_api_core.c / Pololu)
#define VL53L0X_START_OVERHEAD_SET_US                   1320
#define VL53L0X_END_OVERHEAD_US                         960
#define VL53L0X_MSRC_OVERHEAD_US                        660
#define VL53L0X_TCC_OVERHEAD_US                         590
#define VL53L0X_DSS_OVERHEAD_US                         690
#define VL53L0X_PRE_RANGE_OVERHEAD_US                   660
#define VL53L0X_FINAL_RANGE_OVERHEAD_US                 550

// VCSEL period encoding and macro period conversion (STSW-IMG005 vl53l0x_api_core.c / Pololu)
#define VL53L0X_DECODE_VCSEL_PERIOD(regVal)             (((regVal) + 1) << 1)
#define VL53L0X_ENCODE_VCSEL_PERIOD(periodPclks)        (((periodPclks) >> 1) - 1)
#define VL53L0X_CALC_MACRO_PERIOD_NS(vcselPclks)        ((((uint32_t)2304 * (vcselPclks) * 1655) + 500) / 1000)

typedef enum {
    VL53L0X_VCSEL_PRE_RANGE,
    VL53L0X_VCSEL_FINAL_RANGE,
} vl53l0xVcselPeriodType_e;

typedef struct {
    bool tcc;
    bool msrc;
    bool dss;
    bool preRange;
    bool finalRange;
} vl53l0xSequenceStepEnables_t;

typedef struct {
    uint16_t preRangeVcselPeriodPclks;
    uint16_t finalRangeVcselPeriodPclks;
    uint16_t msrcDssTccMclks;
    uint16_t preRangeMclks;
    uint16_t finalRangeMclks;
    uint32_t msrcDssTccUs;
    uint32_t preRangeUs;
    uint32_t finalRangeUs;
} vl53l0xSequenceStepTimeouts_t;

// DefaultTuningSettings from ST VL53L0X API (vl53l0x_tuning.h)
static const uint8_t vl53l0xDefaultTuningSettings[][2] = {
    { 0xFF, 0x01 }, { 0x00, 0x00 },
    { 0xFF, 0x00 }, { 0x09, 0x00 }, { 0x10, 0x00 }, { 0x11, 0x00 },
    { 0x24, 0x01 }, { 0x25, 0xFF }, { 0x75, 0x00 },
    { 0xFF, 0x01 }, { 0x4E, 0x2C }, { 0x48, 0x00 }, { 0x30, 0x20 },
    { 0xFF, 0x00 }, { 0x30, 0x09 }, { 0x54, 0x00 }, { 0x31, 0x04 },
    { 0x32, 0x03 }, { 0x40, 0x83 }, { 0x46, 0x25 }, { 0x60, 0x00 },
    { 0x27, 0x00 }, { 0x50, 0x06 }, { 0x51, 0x00 }, { 0x52, 0x96 },
    { 0x56, 0x08 }, { 0x57, 0x30 }, { 0x61, 0x00 }, { 0x62, 0x00 },
    { 0x64, 0x00 }, { 0x65, 0x00 }, { 0x66, 0xA0 },
    { 0xFF, 0x01 }, { 0x22, 0x32 }, { 0x47, 0x14 }, { 0x49, 0xFF },
    { 0x4A, 0x00 },
    { 0xFF, 0x00 }, { 0x7A, 0x0A }, { 0x7B, 0x00 }, { 0x78, 0x21 },
    { 0xFF, 0x01 }, { 0x23, 0x34 }, { 0x42, 0x00 }, { 0x44, 0xFF },
    { 0x45, 0x26 }, { 0x46, 0x05 }, { 0x40, 0x40 }, { 0x0E, 0x06 },
    { 0x20, 0x1A }, { 0x43, 0x40 },
    { 0xFF, 0x00 }, { 0x34, 0x03 }, { 0x35, 0x44 },
    { 0xFF, 0x01 }, { 0x31, 0x04 }, { 0x4B, 0x09 }, { 0x4C, 0x05 },
    { 0x4D, 0x04 },
    { 0xFF, 0x00 }, { 0x44, 0x00 }, { 0x45, 0x20 }, { 0x47, 0x08 },
    { 0x48, 0x28 }, { 0x67, 0x00 }, { 0x70, 0x04 }, { 0x71, 0x01 },
    { 0x72, 0xFE }, { 0x76, 0x00 }, { 0x77, 0x00 },
    { 0xFF, 0x01 }, { 0x0D, 0x01 },
    { 0xFF, 0x00 }, { 0x80, 0x01 }, { 0x01, 0xF8 },
    { 0xFF, 0x01 }, { 0x8E, 0x01 }, { 0x00, 0x01 }, { 0xFF, 0x00 },
    { 0x80, 0x00 },
};

typedef enum {
    VL53L0X_STATE_CHECK_INT,
    VL53L0X_STATE_READ_STATUS,
    VL53L0X_STATE_READ_RANGE,
    VL53L0X_STATE_CLEAR_INT,
} vl53l0xReadState_e;

static int32_t lastMeasurementCm = RANGEFINDER_OUT_OF_RANGE;
static bool lastMeasurementIsNew = false;
static bool isInitialized = false;
static uint8_t stopVariable = 0;
static uint32_t measurementTimingBudgetUs = VL53L0X_TIMING_BUDGET_US;
static vl53l0xReadState_e readState = VL53L0X_STATE_CHECK_INT;
static uint8_t interruptStatusBuf = 0;
static uint8_t rangeStatusBuf = 0;
static uint8_t rangeMmBuf[2] = { 0 };

static bool vl53l0xReadReg(const extDevice_t *dev, uint8_t reg, uint8_t *value)
{
    return busReadRegisterBuffer(dev, reg, value, 1);
}

static bool vl53l0xReadReg16(const extDevice_t *dev, uint8_t reg, uint16_t *value)
{
    uint8_t bytes[2];
    if (!busReadRegisterBuffer(dev, reg, bytes, sizeof(bytes))) {
        return false;
    }

    *value = ((uint16_t)bytes[0] << 8) | bytes[1];
    return true;
}

static bool vl53l0xReadMulti(const extDevice_t *dev, uint8_t reg, uint8_t *dst, uint8_t count)
{
    return busReadRegisterBuffer(dev, reg, dst, count);
}

static bool vl53l0xWriteReg(const extDevice_t *dev, uint8_t reg, uint8_t value)
{
    return busWriteRegister(dev, reg, value);
}

static bool vl53l0xWriteReg16(const extDevice_t *dev, uint8_t reg, uint16_t value)
{
    return vl53l0xWriteReg(dev, reg, (uint8_t)(value >> 8))
        && vl53l0xWriteReg(dev, (uint8_t)(reg + 1), (uint8_t)(value & 0xFF));
}

static bool vl53l0xWriteRegPairs(const extDevice_t *dev, const uint8_t pairs[][2], size_t count)
{
    for (size_t i = 0; i < count; i++) {
        if (!vl53l0xWriteReg(dev, pairs[i][0], pairs[i][1])) {
            return false;
        }
    }
    return true;
}

static uint32_t timeoutMclksToMicroseconds(uint16_t timeoutPeriodMclks, uint8_t vcselPeriodPclks)
{
    const uint32_t macroPeriodNs = VL53L0X_CALC_MACRO_PERIOD_NS(vcselPeriodPclks);
    return ((timeoutPeriodMclks * macroPeriodNs) + (macroPeriodNs / 2)) / 1000;
}

static uint32_t timeoutMicrosecondsToMclks(uint32_t timeoutPeriodUs, uint8_t vcselPeriodPclks)
{
    const uint32_t macroPeriodNs = VL53L0X_CALC_MACRO_PERIOD_NS(vcselPeriodPclks);
    return ((timeoutPeriodUs * 1000) + (macroPeriodNs / 2)) / macroPeriodNs;
}

// Decode a 16-bit timeout register (PRE_RANGE/FINAL_RANGE_CONFIG_TIMEOUT_MACROP)
// into macro periods (MCLKs). Based on VL53L0X_decode_timeout() in STSW-IMG005
// vl53l0x_api_core.c (adapted via Pololu).
//
// The sensor stores timeouts in a compact mantissa/exponent format so 16 bits
// cover a wide range of MCLK counts:
//   high byte (MSByte) = binary exponent (left-shift count)
//   low byte  (LSByte) = 8-bit mantissa
//   timeout_mclks      = (LSByte * 2^MSByte) + 1
static uint16_t decodeTimeout(uint16_t regVal)
{
    return (uint16_t)((regVal & 0x00FF) << ((regVal & 0xFF00) >> 8)) + 1;
}

// Encode a timeout in macro periods (MCLKs) into the 16-bit mantissa/exponent
// register format above. Based on VL53L0X_encode_timeout() in STSW-IMG005
// vl53l0x_api_core.c (adapted via Pololu).
//
// Subtracts 1 to reverse the "+ 1" bias, then shifts right until the mantissa
// fits in 8 bits (lsByte <= 0xFF), recording the shift count in msByte.
static uint16_t encodeTimeout(uint16_t timeoutMclks)
{
    if (timeoutMclks == 0) {
        return 0;
    }

    uint32_t lsByte = timeoutMclks - 1;
    uint16_t msByte = 0;

    while ((lsByte & 0xFFFFFF00) > 0) {
        lsByte >>= 1;
        msByte++;
    }

    return (uint16_t)((msByte << 8) | (lsByte & 0xFF));
}

// Run one temperature-dependent reference calibration pass (VHV or phase).
// Based on VL53L0X_perform_single_ref_calibration() in STSW-IMG005
// vl53l0x_api_calibration.c (adapted via Pololu/INAV).
//
// The caller first selects the calibration step in SYSTEM_SEQUENCE_CONFIG
// (0x01 for VHV, 0x02 for phase) and passes vhvInitByte (0x40 for VHV,
// 0x00 for phase). This triggers a single-shot run via SYSRANGE_START,
// polls RESULT_INTERRUPT_STATUS until completion or timeout, then clears
// the interrupt and resets SYSRANGE_START.
static bool performSingleRefCalibration(const extDevice_t *dev, uint8_t vhvInitByte)
{
    if (!vl53l0xWriteReg(dev, VL53L0X_REG_SYSRANGE_START, VL53L0X_SYSRANGE_MODE_START_STOP | vhvInitByte)) {
        return false;
    }

    const timeMs_t deadlineMs = millis() + VL53L0X_INIT_TIMEOUT_MS;
    uint8_t interruptStatus = 0;
    do {
        if (!vl53l0xReadReg(dev, VL53L0X_REG_RESULT_INTERRUPT_STATUS, &interruptStatus)) {
            return false;
        }
        if ((interruptStatus & VL53L0X_INTERRUPT_STATUS_MASK) != 0) {
            break;
        }
        if (cmpTimeMs(millis(), deadlineMs) > 0) {
            return false;
        }
    } while (true);

    return vl53l0xWriteReg(dev, VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, VL53L0X_INTERRUPT_CLEAR)
        && vl53l0xWriteReg(dev, VL53L0X_REG_SYSRANGE_START, 0x00);
}

static bool getSequenceStepEnables(const extDevice_t *dev, vl53l0xSequenceStepEnables_t *enables)
{
    uint8_t sequenceConfig = 0;
    if (!vl53l0xReadReg(dev, VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG, &sequenceConfig)) {
        return false;
    }

    enables->tcc = (sequenceConfig >> 4) & 0x01;
    enables->dss = (sequenceConfig >> 3) & 0x01;
    enables->msrc = (sequenceConfig >> 2) & 0x01;
    enables->preRange = (sequenceConfig >> 6) & 0x01;
    enables->finalRange = (sequenceConfig >> 7) & 0x01;
    return true;
}

static bool getVcselPulsePeriod(const extDevice_t *dev, vl53l0xVcselPeriodType_e type, uint8_t *periodPclks)
{
    uint8_t regVal = 0;
    const uint8_t reg = (type == VL53L0X_VCSEL_PRE_RANGE)
        ? VL53L0X_REG_PRE_RANGE_CONFIG_VCSEL_PERIOD
        : VL53L0X_REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD;

    if (!vl53l0xReadReg(dev, reg, &regVal)) {
        return false;
    }

    *periodPclks = VL53L0X_DECODE_VCSEL_PERIOD(regVal);
    return true;
}

static bool getSequenceStepTimeouts(const extDevice_t *dev,
    const vl53l0xSequenceStepEnables_t *enables,
    vl53l0xSequenceStepTimeouts_t *timeouts)
{
    uint8_t preVcsel = 0;
    uint8_t finalVcsel = 0;
    uint8_t msrcReg = 0;
    uint16_t preRangeReg = 0;
    uint16_t finalRangeReg = 0;

    if (!getVcselPulsePeriod(dev, VL53L0X_VCSEL_PRE_RANGE, &preVcsel)
        || !vl53l0xReadReg(dev, VL53L0X_REG_MSRC_CONFIG_TIMEOUT_MACROP, &msrcReg)
        || !vl53l0xReadReg16(dev, VL53L0X_REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI, &preRangeReg)
        || !getVcselPulsePeriod(dev, VL53L0X_VCSEL_FINAL_RANGE, &finalVcsel)
        || !vl53l0xReadReg16(dev, VL53L0X_REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI, &finalRangeReg)) {
        return false;
    }

    timeouts->preRangeVcselPeriodPclks = preVcsel;
    timeouts->msrcDssTccMclks = (uint16_t)msrcReg + 1;
    timeouts->msrcDssTccUs = timeoutMclksToMicroseconds(timeouts->msrcDssTccMclks, preVcsel);

    timeouts->preRangeMclks = decodeTimeout(preRangeReg);
    timeouts->preRangeUs = timeoutMclksToMicroseconds(timeouts->preRangeMclks, preVcsel);

    timeouts->finalRangeVcselPeriodPclks = finalVcsel;
    timeouts->finalRangeMclks = decodeTimeout(finalRangeReg);

    if (enables->preRange) {
        if (timeouts->finalRangeMclks <= timeouts->preRangeMclks) {
            return false;
        }
        timeouts->finalRangeMclks -= timeouts->preRangeMclks;
    }

    timeouts->finalRangeUs = timeoutMclksToMicroseconds(timeouts->finalRangeMclks, finalVcsel);
    return true;
}

static bool setMeasurementTimingBudget(const extDevice_t *dev, uint32_t budgetUs)
{
    if (budgetUs < VL53L0X_MIN_TIMING_BUDGET_US) {
        return false;
    }

    vl53l0xSequenceStepEnables_t enables;
    vl53l0xSequenceStepTimeouts_t timeouts;
    if (!getSequenceStepEnables(dev, &enables)
        || !getSequenceStepTimeouts(dev, &enables, &timeouts)) {
        return false;
    }

    uint32_t usedBudgetUs = VL53L0X_START_OVERHEAD_SET_US + VL53L0X_END_OVERHEAD_US;

    if (enables.tcc) {
        usedBudgetUs += timeouts.msrcDssTccUs + VL53L0X_TCC_OVERHEAD_US;
    }
    if (enables.dss) {
        usedBudgetUs += 2 * (timeouts.msrcDssTccUs + VL53L0X_DSS_OVERHEAD_US);
    } else if (enables.msrc) {
        usedBudgetUs += timeouts.msrcDssTccUs + VL53L0X_MSRC_OVERHEAD_US;
    }
    if (enables.preRange) {
        usedBudgetUs += timeouts.preRangeUs + VL53L0X_PRE_RANGE_OVERHEAD_US;
    }

    if (enables.finalRange) {
        usedBudgetUs += VL53L0X_FINAL_RANGE_OVERHEAD_US;
        if (usedBudgetUs >= budgetUs) {
            return false;
        }

        const uint32_t finalRangeTimeoutUs = budgetUs - usedBudgetUs;
        uint32_t finalRangeTimeoutMclks = timeoutMicrosecondsToMclks(finalRangeTimeoutUs,
            (uint8_t)timeouts.finalRangeVcselPeriodPclks);

        if (enables.preRange) {
            finalRangeTimeoutMclks += timeouts.preRangeMclks;
        }

        if (!vl53l0xWriteReg16(dev, VL53L0X_REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI,
                encodeTimeout((uint16_t)finalRangeTimeoutMclks))) {
            return false;
        }

        measurementTimingBudgetUs = budgetUs;
    }

    return true;
}

static bool setVcselPulsePeriod(const extDevice_t *dev, vl53l0xVcselPeriodType_e type, uint8_t periodPclks)
{
    const uint8_t vcselPeriodReg = VL53L0X_ENCODE_VCSEL_PERIOD(periodPclks);

    vl53l0xSequenceStepEnables_t enables;
    vl53l0xSequenceStepTimeouts_t timeouts;
    if (!getSequenceStepEnables(dev, &enables)
        || !getSequenceStepTimeouts(dev, &enables, &timeouts)) {
        return false;
    }

    if (type == VL53L0X_VCSEL_PRE_RANGE) {
        uint8_t validPhaseHigh;
        switch (periodPclks) {
        case 12:
            validPhaseHigh = 0x18;
            break;
        case 14:
            validPhaseHigh = 0x30;
            break;
        case 16:
            validPhaseHigh = 0x40;
            break;
        case 18:
            validPhaseHigh = 0x50;
            break;
        default:
            return false;
        }

        const uint16_t newPreRangeMclks = (uint16_t)timeoutMicrosecondsToMclks(timeouts.preRangeUs, periodPclks);
        const uint32_t newMsrcMclks = timeoutMicrosecondsToMclks(timeouts.msrcDssTccUs, periodPclks);
        const uint8_t newMsrcReg = (newMsrcMclks > 256) ? 255 : (uint8_t)(newMsrcMclks - 1);

        if (!vl53l0xWriteReg(dev, VL53L0X_REG_PRE_RANGE_CONFIG_VALID_PHASE_HIGH, validPhaseHigh)
            || !vl53l0xWriteReg(dev, VL53L0X_REG_PRE_RANGE_CONFIG_VALID_PHASE_LOW, 0x08)
            || !vl53l0xWriteReg(dev, VL53L0X_REG_PRE_RANGE_CONFIG_VCSEL_PERIOD, vcselPeriodReg)
            || !vl53l0xWriteReg16(dev, VL53L0X_REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI, encodeTimeout(newPreRangeMclks))
            || !vl53l0xWriteReg(dev, VL53L0X_REG_MSRC_CONFIG_TIMEOUT_MACROP, newMsrcReg)) {
            return false;
        }
    } else if (type == VL53L0X_VCSEL_FINAL_RANGE) {
        uint8_t validPhaseHigh;
        uint8_t vcselWidth;
        uint8_t phasecalTimeout;
        uint8_t phasecalLim;

        switch (periodPclks) {
        case 8:
            validPhaseHigh = 0x10;
            vcselWidth = 0x02;
            phasecalTimeout = 0x0C;
            phasecalLim = 0x30;
            break;
        case 10:
            validPhaseHigh = 0x28;
            vcselWidth = 0x03;
            phasecalTimeout = 0x09;
            phasecalLim = 0x20;
            break;
        case 12:
            validPhaseHigh = 0x38;
            vcselWidth = 0x03;
            phasecalTimeout = 0x08;
            phasecalLim = 0x20;
            break;
        case 14:
            validPhaseHigh = 0x48;
            vcselWidth = 0x03;
            phasecalTimeout = 0x07;
            phasecalLim = 0x20;
            break;
        default:
            return false;
        }

        uint32_t newFinalRangeMclks = timeoutMicrosecondsToMclks(timeouts.finalRangeUs, periodPclks);
        if (enables.preRange) {
            newFinalRangeMclks += timeouts.preRangeMclks;
        }

        if (!vl53l0xWriteReg(dev, VL53L0X_REG_FINAL_RANGE_CONFIG_VALID_PHASE_HIGH, validPhaseHigh)
            || !vl53l0xWriteReg(dev, VL53L0X_REG_FINAL_RANGE_CONFIG_VALID_PHASE_LOW, 0x08)
            || !vl53l0xWriteReg(dev, VL53L0X_REG_GLOBAL_CONFIG_VCSEL_WIDTH, vcselWidth)
            || !vl53l0xWriteReg(dev, VL53L0X_REG_ALGO_PHASECAL_CONFIG_TIMEOUT, phasecalTimeout)
            || !vl53l0xWriteReg(dev, VL53L0X_REG_PAGE_SELECT, 0x01)
            || !vl53l0xWriteReg(dev, VL53L0X_REG_ALGO_PHASECAL_LIM, phasecalLim)
            || !vl53l0xWriteReg(dev, VL53L0X_REG_PAGE_SELECT, 0x00)
            || !vl53l0xWriteReg(dev, VL53L0X_REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD, vcselPeriodReg)
            || !vl53l0xWriteReg16(dev, VL53L0X_REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI,
                encodeTimeout((uint16_t)newFinalRangeMclks))) {
            return false;
        }
    } else {
        return false;
    }

    if (!setMeasurementTimingBudget(dev, measurementTimingBudgetUs)) {
        return false;
    }

    // Re-run phase calibration after changing the VCSEL period
    uint8_t sequenceConfig = 0;
    if (!vl53l0xReadReg(dev, VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG, &sequenceConfig)
        || !vl53l0xWriteReg(dev, VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG, VL53L0X_SEQUENCE_PHASE_CALIBRATION)
        || !performSingleRefCalibration(dev, 0x00)
        || !vl53l0xWriteReg(dev, VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG, sequenceConfig)) {
        return false;
    }

    return true;
}

static bool getSpadInfo(const extDevice_t *dev, uint8_t *count, bool *typeIsAperture)
{
    uint8_t reg83 = 0;
    uint8_t tmp = 0;

    if (!vl53l0xWriteReg(dev, VL53L0X_REG_POWER_MANAGEMENT_GO1_POWER_FORCE, 0x01)
        || !vl53l0xWriteReg(dev, VL53L0X_REG_PAGE_SELECT, 0x01)
        || !vl53l0xWriteReg(dev, 0x00, 0x00)
        || !vl53l0xWriteReg(dev, VL53L0X_REG_PAGE_SELECT, 0x06)
        || !vl53l0xReadReg(dev, 0x83, &reg83)
        || !vl53l0xWriteReg(dev, 0x83, reg83 | 0x04)
        || !vl53l0xWriteReg(dev, VL53L0X_REG_PAGE_SELECT, 0x07)
        || !vl53l0xWriteReg(dev, 0x81, 0x01)
        || !vl53l0xWriteReg(dev, VL53L0X_REG_POWER_MANAGEMENT_GO1_POWER_FORCE, 0x01)
        || !vl53l0xWriteReg(dev, 0x94, 0x6B)
        || !vl53l0xWriteReg(dev, 0x83, 0x00)) {
        return false;
    }

    const timeMs_t deadlineMs = millis() + VL53L0X_INIT_TIMEOUT_MS;
    do {
        if (!vl53l0xReadReg(dev, 0x83, &reg83)) {
            return false;
        }
        if (reg83 != 0x00) {
            break;
        }
        if (cmpTimeMs(millis(), deadlineMs) > 0) {
            return false;
        }
    } while (true);

    if (!vl53l0xWriteReg(dev, 0x83, 0x01)
        || !vl53l0xReadReg(dev, 0x92, &tmp)) {
        return false;
    }

    *count = tmp & 0x7F;
    *typeIsAperture = ((tmp >> 7) & 0x01) != 0;

    if (!vl53l0xWriteReg(dev, 0x81, 0x00)
        || !vl53l0xWriteReg(dev, VL53L0X_REG_PAGE_SELECT, 0x06)
        || !vl53l0xReadReg(dev, 0x83, &reg83)
        || !vl53l0xWriteReg(dev, 0x83, reg83 & ~0x04)
        || !vl53l0xWriteReg(dev, VL53L0X_REG_PAGE_SELECT, 0x01)
        || !vl53l0xWriteReg(dev, 0x00, 0x01)
        || !vl53l0xWriteReg(dev, VL53L0X_REG_PAGE_SELECT, 0x00)
        || !vl53l0xWriteReg(dev, VL53L0X_REG_POWER_MANAGEMENT_GO1_POWER_FORCE, 0x00)) {
        return false;
    }

    return true;
}

static bool vl53l0xStartContinuous(const extDevice_t *dev)
{
    return vl53l0xWriteReg(dev, VL53L0X_REG_POWER_MANAGEMENT_GO1_POWER_FORCE, 0x01)
        && vl53l0xWriteReg(dev, VL53L0X_REG_PAGE_SELECT, 0x01)
        && vl53l0xWriteReg(dev, 0x00, 0x00)
        && vl53l0xWriteReg(dev, 0x91, stopVariable)
        && vl53l0xWriteReg(dev, 0x00, 0x01)
        && vl53l0xWriteReg(dev, VL53L0X_REG_PAGE_SELECT, 0x00)
        && vl53l0xWriteReg(dev, VL53L0X_REG_POWER_MANAGEMENT_GO1_POWER_FORCE, 0x00)
        && vl53l0xWriteReg(dev, VL53L0X_REG_SYSRANGE_START, VL53L0X_SYSRANGE_MODE_BACKTOBACK);
}

static bool vl53l0xSoftReset(const extDevice_t *dev)
{
    if (!vl53l0xWriteReg(dev, VL53L0X_REG_SOFT_RESET_GO2_SOFT_RESET_N, 0x00)) {
        return false;
    }

    const timeMs_t resetDeadlineMs = millis() + VL53L0X_INIT_TIMEOUT_MS;
    uint8_t modelId = 0;
    do {
        if (vl53l0xReadReg(dev, VL53L0X_REG_IDENTIFICATION_MODEL_ID, &modelId) && modelId == 0x00) {
            break;
        }
        if (cmpTimeMs(millis(), resetDeadlineMs) > 0) {
            return false;
        }
        delay(1);
    } while (true);

    delay(1);

    if (!vl53l0xWriteReg(dev, VL53L0X_REG_SOFT_RESET_GO2_SOFT_RESET_N, 0x01)) {
        return false;
    }

    // DS11555 t_boot max is 1.2 ms; wait before polling 0xC0 to avoid an initial NACK.
    delay(2);

    const timeMs_t bootDeadlineMs = millis() + VL53L0X_INIT_TIMEOUT_MS;
    do {
        if (vl53l0xReadReg(dev, VL53L0X_REG_IDENTIFICATION_MODEL_ID, &modelId) && modelId == VL53L0X_MODEL_ID) {
            break;
        }
        if (cmpTimeMs(millis(), bootDeadlineMs) > 0) {
            return false;
        }
        delay(1);
    } while (true);

    return true;
}

static bool vl53l0xSensorInit(const extDevice_t *dev)
{
    uint8_t byte = 0;

    if (!vl53l0xSoftReset(dev)) {
        return false;
    }

    // DataInit: enable 2.8V I/O mode and standard I2C mode
    if (!vl53l0xReadReg(dev, VL53L0X_REG_VHV_CONFIG_PAD_SCL_SDA_EXTSUP_HV, &byte)
        || !vl53l0xWriteReg(dev, VL53L0X_REG_VHV_CONFIG_PAD_SCL_SDA_EXTSUP_HV, byte | 0x01)
        || !vl53l0xWriteReg(dev, VL53L0X_REG_I2C_STANDARD_MODE, 0x00)) {
        return false;
    }

    // Read internal StopVariable required when starting ranging
    if (!vl53l0xWriteReg(dev, VL53L0X_REG_POWER_MANAGEMENT_GO1_POWER_FORCE, 0x01)
        || !vl53l0xWriteReg(dev, VL53L0X_REG_PAGE_SELECT, 0x01)
        || !vl53l0xWriteReg(dev, 0x00, 0x00)
        || !vl53l0xReadReg(dev, 0x91, &stopVariable)
        || !vl53l0xWriteReg(dev, 0x00, 0x01)
        || !vl53l0xWriteReg(dev, VL53L0X_REG_PAGE_SELECT, 0x00)
        || !vl53l0xWriteReg(dev, VL53L0X_REG_POWER_MANAGEMENT_GO1_POWER_FORCE, 0x00)) {
        return false;
    }

    // Disable SIGNAL_RATE_MSRC (bit 1) and SIGNAL_RATE_PRE_RANGE (bit 4) limit checks
    if (!vl53l0xReadReg(dev, VL53L0X_REG_MSRC_CONFIG_CONTROL, &byte)
        || !vl53l0xWriteReg(dev, VL53L0X_REG_MSRC_CONFIG_CONTROL, byte | 0x12)
        || !vl53l0xWriteReg16(dev, VL53L0X_REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE, VL53L0X_SIGNAL_RATE_LIMIT_Q9_7)
        || !vl53l0xWriteReg(dev, VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG, VL53L0X_SEQUENCE_ALL_ENABLED)) {
        return false;
    }

    // StaticInit: configure reference SPADs from NVM info
    uint8_t spadCount = 0;
    bool spadTypeIsAperture = false;
    if (!getSpadInfo(dev, &spadCount, &spadTypeIsAperture)) {
        return false;
    }

    uint8_t refSpadMap[VL53L0X_SPAD_MAP_SIZE];
    if (!vl53l0xReadMulti(dev, VL53L0X_REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0, refSpadMap, sizeof(refSpadMap))) {
        return false;
    }

    if (!vl53l0xWriteReg(dev, VL53L0X_REG_PAGE_SELECT, 0x01)
        || !vl53l0xWriteReg(dev, VL53L0X_REG_DYNAMIC_SPAD_REF_EN_START_OFFSET, 0x00)
        || !vl53l0xWriteReg(dev, VL53L0X_REG_DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD, 0x2C)
        || !vl53l0xWriteReg(dev, VL53L0X_REG_PAGE_SELECT, 0x00)
        || !vl53l0xWriteReg(dev, VL53L0X_REG_GLOBAL_CONFIG_REF_EN_START_SELECT, 0xB4)) {
        return false;
    }

    const uint8_t firstSpadToEnable = spadTypeIsAperture ? VL53L0X_SPAD_FIRST_APERTURE : 0;
    uint8_t spadsEnabled = 0;
    for (uint8_t i = 0; i < VL53L0X_SPAD_COUNT_TOTAL; i++) {
        if (i < firstSpadToEnable || spadsEnabled == spadCount) {
            refSpadMap[i / 8] &= ~(1U << (i % 8));
        } else if ((refSpadMap[i / 8] >> (i % 8)) & 0x01) {
            spadsEnabled++;
        }
    }

    for (uint8_t i = 0; i < sizeof(refSpadMap); i++) {
        if (!vl53l0xWriteReg(dev, (uint8_t)(VL53L0X_REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0 + i), refSpadMap[i])) {
            return false;
        }
    }

    // Load ST default tuning settings
    if (!vl53l0xWriteRegPairs(dev, vl53l0xDefaultTuningSettings, ARRAYLEN(vl53l0xDefaultTuningSettings))) {
        return false;
    }

    // Configure GPIO interrupt for new sample ready (active low)
    if (!vl53l0xWriteReg(dev, VL53L0X_REG_SYSTEM_INTERRUPT_CONFIG_GPIO, VL53L0X_INTERRUPT_GPIO_NEW_SAMPLE_READY)
        || !vl53l0xReadReg(dev, VL53L0X_REG_GPIO_HV_MUX_ACTIVE_HIGH, &byte)
        || !vl53l0xWriteReg(dev, VL53L0X_REG_GPIO_HV_MUX_ACTIVE_HIGH, byte & ~0x10)
        || !vl53l0xWriteReg(dev, VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, VL53L0X_INTERRUPT_CLEAR)) {
        return false;
    }

    if (!vl53l0xWriteReg(dev, VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG, VL53L0X_SEQUENCE_DEFAULT_ENABLED)
        || !setMeasurementTimingBudget(dev, VL53L0X_TIMING_BUDGET_US)) {
        return false;
    }

    // Perform VHV and phase reference calibrations
    if (!vl53l0xWriteReg(dev, VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG, VL53L0X_SEQUENCE_VHV_CALIBRATION)
        || !performSingleRefCalibration(dev, 0x40)
        || !vl53l0xWriteReg(dev, VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG, VL53L0X_SEQUENCE_PHASE_CALIBRATION)
        || !performSingleRefCalibration(dev, 0x00)
        || !vl53l0xWriteReg(dev, VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG, VL53L0X_SEQUENCE_DEFAULT_ENABLED)) {
        return false;
    }

    // Configure long-range profile: re-disable MSRC/pre-range signal rate limit
    // checks (reset to 0x00 by default tuning settings), lower final-range signal
    // rate limit to 0.1 MCPS, and set long-range VCSEL pulse periods (18 / 14).
    if (!vl53l0xReadReg(dev, VL53L0X_REG_MSRC_CONFIG_CONTROL, &byte)
        || !vl53l0xWriteReg(dev, VL53L0X_REG_MSRC_CONFIG_CONTROL, byte | 0x12)
        || !vl53l0xWriteReg16(dev, VL53L0X_REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE, VL53L0X_LONG_RANGE_SIGNAL_RATE_LIMIT_Q9_7)
        || !setVcselPulsePeriod(dev, VL53L0X_VCSEL_PRE_RANGE, VL53L0X_VCSEL_PRE_RANGE_PCLKS)
        || !setVcselPulsePeriod(dev, VL53L0X_VCSEL_FINAL_RANGE, VL53L0X_VCSEL_FINAL_RANGE_PCLKS)) {
        return false;
    }

    return vl53l0xStartContinuous(dev);
}

static void vl53l0xInit(rangefinderDev_t *rangefinder)
{
    isInitialized = false;
    lastMeasurementIsNew = false;
    lastMeasurementCm = RANGEFINDER_OUT_OF_RANGE;
    readState = VL53L0X_STATE_CHECK_INT;

    isInitialized = vl53l0xSensorInit(&rangefinder->dev);
}

static void vl53l0xRecordHardwareFailure(void)
{
    lastMeasurementIsNew = false;
    lastMeasurementCm = RANGEFINDER_HARDWARE_FAILURE;
    readState = VL53L0X_STATE_CHECK_INT;
}

static void vl53l0xUpdate(rangefinderDev_t *rangefinder)
{
    if (!isInitialized) {
        return;
    }

    const extDevice_t *dev = &rangefinder->dev;

    // Do not start a transfer while another device or our previous async step uses the bus.
    bool busError = false;
    if (busBusy(dev, &busError)) {
        return;
    }

    // If our previous non-blocking transfer ended in a bus error, discard its buffer and restart.
    if (busError && readState != VL53L0X_STATE_CHECK_INT) {
        vl53l0xRecordHardwareFailure();
        return;
    }

    switch (readState) {
    default:
    case VL53L0X_STATE_CHECK_INT:
        if (!busReadRegisterBufferStart(dev, VL53L0X_REG_RESULT_INTERRUPT_STATUS, &interruptStatusBuf, sizeof(interruptStatusBuf))) {
            vl53l0xRecordHardwareFailure();
            return;
        }
        readState = VL53L0X_STATE_READ_STATUS;
        break;

    case VL53L0X_STATE_READ_STATUS:
        if ((interruptStatusBuf & VL53L0X_INTERRUPT_STATUS_MASK) == 0) {
            if (!busReadRegisterBufferStart(dev, VL53L0X_REG_RESULT_INTERRUPT_STATUS, &interruptStatusBuf, sizeof(interruptStatusBuf))) {
                vl53l0xRecordHardwareFailure();
            }
            return;
        }
        if (!busReadRegisterBufferStart(dev, VL53L0X_REG_RESULT_RANGE_STATUS, &rangeStatusBuf, sizeof(rangeStatusBuf))) {
            vl53l0xRecordHardwareFailure();
            return;
        }
        readState = VL53L0X_STATE_READ_RANGE;
        break;

    case VL53L0X_STATE_READ_RANGE:
        if (!busReadRegisterBufferStart(dev, VL53L0X_REG_RESULT_RANGE_MM, rangeMmBuf, sizeof(rangeMmBuf))) {
            vl53l0xRecordHardwareFailure();
            return;
        }
        readState = VL53L0X_STATE_CLEAR_INT;
        break;

    case VL53L0X_STATE_CLEAR_INT: {
        const uint8_t rangeStatus = (rangeStatusBuf & VL53L0X_RANGE_STATUS_MASK) >> VL53L0X_RANGE_STATUS_SHIFT;
        const uint16_t distanceMm = ((uint16_t)rangeMmBuf[0] << 8) | rangeMmBuf[1];

        if (!busWriteRegisterStart(dev, VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, VL53L0X_INTERRUPT_CLEAR)) {
            vl53l0xRecordHardwareFailure();
            return;
        }

        const bool rangeValid = (rangeStatus == VL53L0X_RANGE_STATUS_VALID)
            && ((interruptStatusBuf & VL53L0X_INTERRUPT_RANGE_ERROR_MASK) == 0);
        lastMeasurementCm = rangeValid ? (int32_t)(distanceMm / 10) : RANGEFINDER_OUT_OF_RANGE;
        lastMeasurementIsNew = true;
        readState = VL53L0X_STATE_CHECK_INT;
        break;
    }
    }
}

static int32_t vl53l0xGetDistance(rangefinderDev_t *dev)
{
    if (!isInitialized) {
        return RANGEFINDER_HARDWARE_FAILURE;
    }

    if (lastMeasurementIsNew) {
        lastMeasurementIsNew = false;
        return (lastMeasurementCm <= dev->maxRangeCm) ? lastMeasurementCm : RANGEFINDER_OUT_OF_RANGE;
    }

    if (lastMeasurementCm == RANGEFINDER_HARDWARE_FAILURE) {
        return RANGEFINDER_HARDWARE_FAILURE;
    }

    return RANGEFINDER_NO_NEW_DATA;
}

static bool deviceDetect(const extDevice_t *dev)
{
    for (int retry = 0; retry < VL53L0X_DETECT_RETRIES; retry++) {
        if (retry > 0) {
            delay(VL53L0X_DETECT_RETRY_DELAY_MS);
        }

        uint8_t modelId = 0;
        if (vl53l0xReadReg(dev, VL53L0X_REG_IDENTIFICATION_MODEL_ID, &modelId)
            && modelId == VL53L0X_MODEL_ID) {
            return true;
        }
    }

    return false;
}

bool vl53l0xDetect(rangefinderDev_t *rangefinder)
{
    extDevice_t *dev = &rangefinder->dev;
    bool defaultAddressApplied = false;

    if (!dev->bus || (dev->bus->busType != BUS_TYPE_I2C)) {
        return false;
    }

    if (dev->busType_u.i2c.address == 0) {
        dev->busType_u.i2c.address = VL53L0X_I2C_ADDR;
        defaultAddressApplied = true;
    }

    if (!deviceDetect(dev)) {
        if (defaultAddressApplied) {
            dev->busType_u.i2c.address = 0;
        }
        return false;
    }

    busDeviceRegister(dev);

    rangefinder->delayMs = RANGEFINDER_VL53L0X_TASK_PERIOD_MS;
    rangefinder->maxRangeCm = VL53L0X_MAX_RANGE_CM;
    rangefinder->detectionConeDeciDegrees = VL53L0X_DETECTION_CONE_DECIDEGREES;
    rangefinder->detectionConeExtendedDeciDegrees = VL53L0X_DETECTION_CONE_DECIDEGREES;

    rangefinder->init = &vl53l0xInit;
    rangefinder->update = &vl53l0xUpdate;
    rangefinder->read = &vl53l0xGetDistance;

    return true;
}

#endif // USE_RANGEFINDER && USE_RANGEFINDER_VL53L0X && USE_I2C
