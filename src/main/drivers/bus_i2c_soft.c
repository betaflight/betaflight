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

#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

#ifdef USE_SOFT_I2C

#include "build/build_config.h"

#include "common/utils.h"

#include "drivers/bus_i2c.h"
#include "drivers/bus_i2c_utils.h"
#include "drivers/io.h"
#include "drivers/system.h"

#include "pg/bus_i2c.h"

// Software I2C driver, bit-banged on SOFT_I2C_SCL / SOFT_I2C_SDA.

static IO_t scl;
static IO_t sda;
static uint32_t i2cLowCycles = 0;
static uint32_t i2cHighCycles = 0;
static volatile uint16_t i2cErrorCount = 0;

typedef enum {
    SOFT_I2C_IDLE = 0,
    SOFT_I2C_READ_RESTART,
    SOFT_I2C_READ_DATA,
} softI2cState_e;

static struct {
    softI2cState_e state;
    uint8_t addr;
    uint8_t remaining;
    uint8_t *buf;
    bool error;
} softI2cAsync;

#define SCL_H         IOHi(scl)
#define SCL_L         IOLo(scl)

#define SDA_H         IOHi(sda)
#define SDA_L         IOLo(sda)

#define SCL_read      IORead(scl)
#define SDA_read      IORead(sda)

#define I2C_DIR_WRITE 0
#define I2C_DIR_READ  1
#define SOFT_I2C_READ_CHUNK_BYTES 2

#if !defined(SOFT_I2C_SCL) || !defined(SOFT_I2C_SDA)
#error "Must define the software i2c pins (SOFT_I2C_SCL and SOFT_I2C_SDA) in target.h"
#endif

static void I2C_delayCycles(uint32_t cycles)
{
    const uint32_t start = getCycleCounter();
    while ((uint32_t)(getCycleCounter() - start) < cycles) {
    }
}

static void I2C_delayLow(void)
{
    I2C_delayCycles(i2cLowCycles);
}

static void I2C_delayHigh(void)
{
    I2C_delayCycles(i2cHighCycles);
}

static bool I2C_Start(void)
{
    SDA_H;
    I2C_delayLow();
    SCL_H;
    I2C_delayHigh();
    if (!SDA_read) {
        return false;
    }
    SDA_L;
    I2C_delayHigh();
    if (SDA_read) {
        return false;
    }
    SCL_L;
    return true;
}

static void I2C_Stop(void)
{
    SCL_L;
    SDA_L;
    I2C_delayLow();
    SCL_H;
    I2C_delayHigh();
    SDA_H;
    I2C_delayLow();
}

static void I2C_Ack(void)
{
    SCL_L;
    SDA_L;
    I2C_delayLow();
    SCL_H;
    I2C_delayHigh();
    SCL_L;
}

static void I2C_NoAck(void)
{
    SCL_L;
    SDA_H;
    I2C_delayLow();
    SCL_H;
    I2C_delayHigh();
    SCL_L;
}

static bool I2C_WaitAck(void)
{
    SCL_L;
    SDA_H;
    I2C_delayLow();
    SCL_H;
    I2C_delayHigh();
    if (SDA_read) {
        SCL_L;
        return false;
    }
    SCL_L;
    return true;
}

static void I2C_SendByte(uint8_t byte)
{
    uint8_t i = 8;
    while (i--) {
        SCL_L;
        if (byte & 0x80) {
            SDA_H;
        }
        else {
            SDA_L;
        }
        byte <<= 1;
        I2C_delayLow();
        SCL_H;
        I2C_delayHigh();
    }
    SCL_L;
}

static uint8_t I2C_ReceiveByte(void)
{
    uint8_t i = 8;
    uint8_t byte = 0;

    SDA_H;
    while (i--) {
        byte <<= 1;
        SCL_L;
        I2C_delayLow();
        SCL_H;
        I2C_delayHigh();
        if (SDA_read) {
            byte |= 0x01;
        }
    }
    SCL_L;
    return byte;
}

void i2cPinConfigure(const i2cConfig_t *i2cConfig)
{
    // SOFT_I2C_SCL and SOFT_I2C_SDA set the pins at build time. The settings in i2cConfig have no effect.
    UNUSED(i2cConfig);
}

void i2cInit(i2cDevice_e device)
{
    if (device != I2CDEV_1) {
        return;
    }

    scl = IOGetByTag(IO_TAG(SOFT_I2C_SCL));
    sda = IOGetByTag(IO_TAG(SOFT_I2C_SDA));

    if (!scl || !sda) {
        return;
    }

    // I2C Fast-Mode (400 kHz): t_LOW >= 1.3 us, t_HIGH >= 0.6 us
    const uint32_t cyclesPerUs = clockMicrosToCycles(1);
    i2cLowCycles = (cyclesPerUs * 14) / 10;
    i2cHighCycles = (cyclesPerUs * 8) / 10;
    softI2cAsync.state = SOFT_I2C_IDLE;
    softI2cAsync.error = false;

    IOInit(scl, OWNER_I2C_SCL, RESOURCE_INDEX(device));
    IOInit(sda, OWNER_I2C_SDA, RESOURCE_INDEX(device));

    // Clock out a stuck device. This leaves both pins as open-drain outputs, released high.
    i2cUnstick(scl, sda);
}

static void i2cAsyncAbort(void)
{
    I2C_Stop();
    i2cErrorCount++;
    softI2cAsync.state = SOFT_I2C_IDLE;
    softI2cAsync.error = true;
}

static void i2cAsyncStepRead(void)
{
    if (softI2cAsync.state == SOFT_I2C_READ_RESTART) {
        if (!I2C_Start()) {
            i2cAsyncAbort();
            return;
        }
        I2C_SendByte((softI2cAsync.addr << 1) | I2C_DIR_READ);
        if (!I2C_WaitAck()) {
            i2cAsyncAbort();
            return;
        }
        softI2cAsync.state = SOFT_I2C_READ_DATA;
    }

    // Receive up to 2 bytes per scheduler tick so each step fits inside an 8 kHz gyro slot.
    uint8_t chunk = (softI2cAsync.remaining > SOFT_I2C_READ_CHUNK_BYTES) ? SOFT_I2C_READ_CHUNK_BYTES : softI2cAsync.remaining;
    while (chunk--) {
        *softI2cAsync.buf++ = I2C_ReceiveByte();
        softI2cAsync.remaining--;
        if (softI2cAsync.remaining == 0) {
            I2C_NoAck();
            I2C_Stop();
            softI2cAsync.state = SOFT_I2C_IDLE;
        } else {
            I2C_Ack();
        }
    }
}

bool i2cBusy(i2cDevice_e device, bool *error)
{
    if (device != I2CDEV_1) {
        if (error) {
            *error = false;
        }
        return false;
    }

    if (softI2cAsync.state != SOFT_I2C_IDLE) {
        i2cAsyncStepRead();
        if (error) {
            *error = softI2cAsync.error;
        }
        // Return true on the tick we did bus work so the caller yields before starting the next transfer.
        return true;
    }

    if (error) {
        *error = softI2cAsync.error;
    }
    return false;
}

bool i2cWriteBuffer(i2cDevice_e device, uint8_t addr, uint8_t reg, uint8_t len, uint8_t *data)
{
    if (device != I2CDEV_1 || !scl || !sda || softI2cAsync.state != SOFT_I2C_IDLE) {
        return false;
    }

    softI2cAsync.error = false;

    if (!I2C_Start()) {
        i2cErrorCount++;
        softI2cAsync.error = true;
        return false;
    }
    I2C_SendByte((addr << 1) | I2C_DIR_WRITE);
    if (!I2C_WaitAck()) {
        I2C_Stop();
        i2cErrorCount++;
        softI2cAsync.error = true;
        return false;
    }
    I2C_SendByte(reg);
    if (!I2C_WaitAck()) {
        I2C_Stop();
        i2cErrorCount++;
        softI2cAsync.error = true;
        return false;
    }
    for (uint8_t i = 0; i < len; i++) {
        I2C_SendByte(data[i]);
        if (!I2C_WaitAck()) {
            I2C_Stop();
            i2cErrorCount++;
            softI2cAsync.error = true;
            return false;
        }
    }
    I2C_Stop();
    return true;
}

bool i2cWrite(i2cDevice_e device, uint8_t addr, uint8_t reg, uint8_t data)
{
    return i2cWriteBuffer(device, addr, reg, 1, &data);
}

bool i2cRead(i2cDevice_e device, uint8_t addr, uint8_t reg, uint8_t len, uint8_t *buf)
{
    if (device != I2CDEV_1 || !scl || !sda || softI2cAsync.state != SOFT_I2C_IDLE) {
        return false;
    }

    softI2cAsync.error = false;

    if (!I2C_Start()) {
        i2cErrorCount++;
        softI2cAsync.error = true;
        return false;
    }
    I2C_SendByte((addr << 1) | I2C_DIR_WRITE);
    if (!I2C_WaitAck()) {
        I2C_Stop();
        i2cErrorCount++;
        softI2cAsync.error = true;
        return false;
    }
    I2C_SendByte(reg);
    if (!I2C_WaitAck()) {
        I2C_Stop();
        i2cErrorCount++;
        softI2cAsync.error = true;
        return false;
    }
    if (!I2C_Start()) {
        I2C_Stop();
        i2cErrorCount++;
        softI2cAsync.error = true;
        return false;
    }
    I2C_SendByte((addr << 1) | I2C_DIR_READ);
    if (!I2C_WaitAck()) {
        I2C_Stop();
        i2cErrorCount++;
        softI2cAsync.error = true;
        return false;
    }
    while (len) {
        *buf = I2C_ReceiveByte();
        if (len == 1) {
            I2C_NoAck();
        }
        else {
            I2C_Ack();
        }
        buf++;
        len--;
    }
    I2C_Stop();
    return true;
}

bool i2cReadBuffer(i2cDevice_e device, uint8_t addr, uint8_t reg, uint8_t len, uint8_t *buf)
{
    if (device != I2CDEV_1 || !scl || !sda || len == 0 || softI2cAsync.state != SOFT_I2C_IDLE) {
        return false;
    }

    softI2cAsync.error = false;

    // Phase 1: send device address + register pointer and hold SCL low until i2cBusy() completes Phase 2.
    if (!I2C_Start()) {
        i2cErrorCount++;
        softI2cAsync.error = true;
        return false;
    }
    I2C_SendByte((addr << 1) | I2C_DIR_WRITE);
    if (!I2C_WaitAck()) {
        I2C_Stop();
        i2cErrorCount++;
        softI2cAsync.error = true;
        return false;
    }
    I2C_SendByte(reg);
    if (!I2C_WaitAck()) {
        I2C_Stop();
        i2cErrorCount++;
        softI2cAsync.error = true;
        return false;
    }

    softI2cAsync.addr = addr;
    softI2cAsync.remaining = len;
    softI2cAsync.buf = buf;
    softI2cAsync.state = SOFT_I2C_READ_RESTART;
    return true;
}

uint16_t i2cGetErrorCounter(void)
{
    return i2cErrorCount;
}

#endif
