/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#include <stdbool.h>

#include "platform.h"

#include "drivers/io_types.h"

#ifndef I2C_DEVICE
#define I2C_DEVICE I2CINVALID
#endif

typedef enum {
    I2CINVALID = -1,
    I2CDEV_FIRST = 0,
#if defined(USE_I2C_DEVICE_0)
    I2CDEV_0   = I2CDEV_FIRST,
    I2CDEV_1,
#else
    I2CDEV_1   = I2CDEV_FIRST,
#endif
    I2CDEV_2,
    I2CDEV_3,
    I2CDEV_4,
    I2CDEV_5,
    I2CDEV_6,
    I2CDEV_7,
    I2CDEV_8,
    I2CDEV_9,
    I2CDEV_10,
} i2cDevice_e;

// Macros to convert between CLI bus number and i2cDevice_e.
#define I2C_CFG_TO_DEV(x)   ((x) - 1)
#define I2C_DEV_TO_CFG(x)   ((x) + 1)

// I2C device address range in 7-bit address mode
#define I2C_ADDR7_MIN       8
#define I2C_ADDR7_MAX       119

struct i2cConfig_s;
void i2cPinConfigure(const struct i2cConfig_s *i2cConfig);
void i2cInit(i2cDevice_e device);
// Writes always send reg. On some platforms, i2cRead() with reg 0xFF sends no register byte.
bool i2cWriteBuffer(i2cDevice_e device, uint8_t addr_, uint8_t reg_, uint8_t len_, uint8_t *data);
bool i2cWrite(i2cDevice_e device, uint8_t addr_, uint8_t reg, uint8_t data);
bool i2cReadBuffer(i2cDevice_e device, uint8_t addr_, uint8_t reg, uint8_t len, uint8_t* buf);
bool i2cRead(i2cDevice_e device, uint8_t addr_, uint8_t reg, uint8_t len, uint8_t* buf);
bool i2cBusy(i2cDevice_e device, bool *error);

#if I2C_TRAIT_TRACKED_TRANSFER
typedef enum {
    I2C_TRANSFER_IDLE = 0,
    I2C_TRANSFER_PENDING,
    I2C_TRANSFER_COMPLETE,
    I2C_TRANSFER_ERROR,
} i2cTransferResult_e;

// Queue one register read or write; false means no request was queued.
// Initialize result to IDLE. Keep data and result alive while PENDING.
// Poll i2cBusy() to service the bus timeout. Only this transfer updates result.
bool i2cStartRegisterTransfer(i2cDevice_e device, uint8_t address, uint8_t reg, bool read,
    uint8_t *data, uint8_t length, volatile i2cTransferResult_e *result);
#endif

uint16_t i2cGetErrorCounter(void);
uint8_t i2cGetRegisteredDeviceCount(void);
