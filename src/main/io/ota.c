/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify it under the terms of the GNU General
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

#include <stdarg.h>
#include <string.h>
#include <strings.h>

#include "platform.h"

#if defined(USE_OTA)

#include "common/maths.h"
#include "common/printf.h"
#include "common/utils.h"
#include "drivers/serial.h"
#include "drivers/time.h"

#include "io/ota.h"
#include "platform/ota.h"

// `ota upload` receives the application image over the CLI serial port with
// XMODEM-CRC (128 or 1024 byte blocks) and hands it to the platform OTA writer
// in 4 KB sectors, the flash erase granularity. XMODEM gives per-block
// acknowledge/retry flow control, which a raw byte stream over USB VCP cannot.

#define XMODEM_SOH  0x01u
#define XMODEM_STX  0x02u
#define XMODEM_EOT  0x04u
#define XMODEM_ACK  0x06u
#define XMODEM_NAK  0x15u
#define XMODEM_CAN  0x18u
#define XMODEM_CRC  0x43u   // 'C'

#define XMODEM_MAX_ERRORS 10
#define XMODEM_IDLE_MS    3000

#define OTA_SECTOR_SIZE 4096u

static void otaSerialPut(void *p, char ch)
{
    serialWrite((serialPort_t *)p, ch);
}

static void otaPrintf(serialPort_t *port, const char *format, ...)
{
    va_list va;
    va_start(va, format);
    tfp_format(port, otaSerialPut, format, va);
    va_end(va);
}

static uint8_t otaSector[OTA_SECTOR_SIZE];
static uint8_t xmodemBlock[1024];
static uint32_t otaBuffered;
static uint32_t otaWriteOffset;
static uint32_t otaReceived;

static const char *otaResultName(otaResult_t result)
{
    switch (result) {
    case OTA_RESULT_OK:
        return "ok";
    case OTA_RESULT_UNSUPPORTED:
        return "not supported";
    case OTA_RESULT_NO_SLOT:
        return "no target slot";
    case OTA_RESULT_SIZE:
        return "size out of range";
    case OTA_RESULT_SEQUENCE:
        return "write out of sequence";
    case OTA_RESULT_FLASH:
        return "flash error";
    case OTA_RESULT_IMAGE_HEADER:
        return "not a valid application image";
    case OTA_RESULT_IMAGE_CHECKSUM:
        return "image checksum mismatch";
    case OTA_RESULT_BOOT_PARTITION:
        return "boot slot switch failed";
    }
    return "unknown error";
}

static uint16_t xmodemCrc16(const uint8_t *data, uint32_t len)
{
    uint16_t crc = 0;
    while (len--) {
        crc ^= (uint16_t)(*data++) << 8;
        for (int i = 0; i < 8; i++) {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static bool serialReadTimeout(serialPort_t *port, uint8_t *out, uint32_t timeoutMs)
{
    const timeMs_t start = millis();
    while ((uint32_t)(millis() - start) < timeoutMs) {
        if (serialRxBytesWaiting(port)) {
            *out = serialRead(port);
            return true;
        }
    }
    return false;
}

static bool xmodemReadBlock(serialPort_t *port, uint32_t dataSize, uint8_t *block, uint8_t *number)
{
    uint8_t complement;
    uint8_t crcBytes[2];
    if (!serialReadTimeout(port, number, 1000) || !serialReadTimeout(port, &complement, 1000)) {
        return false;
    }
    for (uint32_t i = 0; i < dataSize; i++) {
        if (!serialReadTimeout(port, &block[i], 1000)) {
            return false;
        }
    }
    if (!serialReadTimeout(port, &crcBytes[0], 1000) || !serialReadTimeout(port, &crcBytes[1], 1000)) {
        return false;
    }
    if (complement != (uint8_t)(~*number)) {
        return false;
    }
    const uint16_t crc = ((uint16_t)crcBytes[0] << 8) | crcBytes[1];
    return crc == xmodemCrc16(block, dataSize);
}

static otaResult_t otaFeed(const uint8_t *data, uint32_t len)
{
    otaReceived += len;
    while (len) {
        const uint32_t chunk = MIN(len, OTA_SECTOR_SIZE - otaBuffered);
        memcpy(otaSector + otaBuffered, data, chunk);
        otaBuffered += chunk;
        data += chunk;
        len -= chunk;
        if (otaBuffered == OTA_SECTOR_SIZE) {
            const otaResult_t result = otaPlatformWrite(otaWriteOffset, otaSector, OTA_SECTOR_SIZE);
            if (result != OTA_RESULT_OK) {
                return result;
            }
            otaBuffered = 0;
            otaWriteOffset += OTA_SECTOR_SIZE;
        }
    }
    return OTA_RESULT_OK;
}

// Pad the last partial sector with 0xFF (the erased flash value) so it can be
// programmed as one sector; the image length comes from the image itself.
static otaResult_t otaFlushSector(void)
{
    if (!otaBuffered) {
        return OTA_RESULT_OK;
    }
    memset(otaSector + otaBuffered, 0xFF, OTA_SECTOR_SIZE - otaBuffered);
    const otaResult_t result = otaPlatformWrite(otaWriteOffset, otaSector, OTA_SECTOR_SIZE);
    if (result == OTA_RESULT_OK) {
        otaBuffered = 0;
        otaWriteOffset += OTA_SECTOR_SIZE;
    }
    return result;
}

static void xmodemCancel(serialPort_t *port)
{
    serialWrite(port, XMODEM_CAN);
    serialWrite(port, XMODEM_CAN);
}

static void otaPrintInfo(serialPort_t *port)
{
    otaSlotInfo_t info;
    if (!otaPlatformGetSlotInfo(&info) || info.runningSlot == OTA_SLOT_NONE) {
        otaPrintf(port, "OTA: not available\r\n");
        return;
    }
    otaPrintf(port, "OTA: running slot %d, next slot %d, slot size %lu\r\n", info.runningSlot, info.nextSlot, (unsigned long)info.slotSize);
    otaPrintf(port, "OTA: use 'ota upload' to write an application image to the next slot\r\n");
}

static void otaUpload(serialPort_t *port)
{
    otaSlotInfo_t info;
    if (!otaPlatformGetSlotInfo(&info) || info.nextSlot == OTA_SLOT_NONE) {
        otaPrintf(port, "OTA: no target slot\r\n");
        return;
    }
    otaResult_t result = otaPlatformBegin();
    if (result != OTA_RESULT_OK) {
        otaPrintf(port, "OTA: cannot start update: %s\r\n", otaResultName(result));
        return;
    }
    otaBuffered = 0;
    otaWriteOffset = 0;
    otaReceived = 0;

    otaPrintf(port, "OTA: send the application image (not the merged image) with XMODEM-CRC\r\n");
    otaPrintf(port, "OTA: waiting for transfer...\r\n");

    const char *failure = NULL;
    uint8_t expectedNumber = 1;
    uint32_t errors = 0;
    bool started = false;
    timeMs_t lastActivity = millis();
    serialWrite(port, XMODEM_CRC);

    for (;;) {
        uint8_t c;
        if (!serialReadTimeout(port, &c, 50)) {
            if ((uint32_t)(millis() - lastActivity) < XMODEM_IDLE_MS) {
                continue;
            }
            lastActivity = millis();
            if (!started) {
                serialWrite(port, XMODEM_CRC);
            } else if (++errors >= XMODEM_MAX_ERRORS) {
                xmodemCancel(port);
                failure = "timeout";
                break;
            } else {
                serialWrite(port, XMODEM_NAK);
            }
            continue;
        }
        lastActivity = millis();

        if (c == XMODEM_EOT) {
            serialWrite(port, XMODEM_ACK);
            result = otaFlushSector();
            if (result == OTA_RESULT_OK) {
                result = otaPlatformFinish(otaReceived);
            }
            break;
        }
        if (c == XMODEM_CAN || c == 0x03) {
            failure = "cancelled";
            break;
        }
        if (c != XMODEM_SOH && c != XMODEM_STX) {
            continue;
        }

        const uint32_t dataSize = (c == XMODEM_STX) ? 1024u : 128u;
        uint8_t number;
        if (!xmodemReadBlock(port, dataSize, xmodemBlock, &number)) {
            if (++errors >= XMODEM_MAX_ERRORS) {
                xmodemCancel(port);
                failure = "too many transfer errors";
                break;
            }
            serialWrite(port, XMODEM_NAK);
            continue;
        }
        if (number == (uint8_t)(expectedNumber - 1)) {
            // Retransmission of the block already accepted because an ACK was lost.
            serialWrite(port, XMODEM_ACK);
            continue;
        }
        if (number != expectedNumber) {
            if (++errors >= XMODEM_MAX_ERRORS) {
                xmodemCancel(port);
                failure = "too many transfer errors";
                break;
            }
            serialWrite(port, XMODEM_NAK);
            continue;
        }

        result = otaFeed(xmodemBlock, dataSize);
        if (result != OTA_RESULT_OK) {
            xmodemCancel(port);
            break;
        }
        errors = 0;
        started = true;
        expectedNumber++;
        serialWrite(port, XMODEM_ACK);
    }

    if (!failure && result != OTA_RESULT_OK) {
        failure = otaResultName(result);
    }
    if (!failure) {
        otaPrintf(port, "OTA: image written, boot slot switched to slot %d, %lu bytes\r\n", info.nextSlot, (unsigned long)otaReceived);
        otaPrintf(port, "OTA: type 'exit' to reboot into the new image\r\n");
    } else {
        otaPlatformAbort();
        otaPrintf(port, "OTA: update failed: %s\r\n", failure);
    }
}

void otaCliProcess(serialPort_t *port, const char *cmdName, char *cmdline)
{
    UNUSED(cmdName);

    if (!cmdline || cmdline[0] == '\0' || strcasecmp(cmdline, "status") == 0) {
        otaPrintInfo(port);
    } else if (strcasecmp(cmdline, "upload") == 0) {
        otaUpload(port);
    } else {
        otaPrintf(port, "usage: ota [status|upload]\r\n");
    }
}

#endif
