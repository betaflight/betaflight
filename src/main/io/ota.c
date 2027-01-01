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
#include <stdbool.h>
#include <string.h>

#include "platform.h"

#if ENABLE_OTA

#include "common/crc.h"
#include "common/maths.h"
#include "common/utils.h"
#include "drivers/serial.h"
#include "drivers/time.h"

#include "io/ota.h"
#include "platform/ota.h"

// `ota upload` receives the application image over the CLI serial port with
// XMODEM-CRC (128 or 1024 byte blocks) and appends it to the platform OTA
// writer. XMODEM gives per-block acknowledge/retry flow control, which a raw
// byte stream over USB VCP cannot.

#define XMODEM_SOH  0x01u
#define XMODEM_STX  0x02u
#define XMODEM_EOT  0x04u
#define XMODEM_ACK  0x06u
#define XMODEM_NAK  0x15u
#define XMODEM_CAN  0x18u
#define XMODEM_CRC  0x43u   // 'C'
#define XMODEM_CTRL_C 0x03u

#define XMODEM_MAX_ERRORS          10
#define XMODEM_START_RETRIES       20
#define XMODEM_IDLE_MS             3000
#define XMODEM_BYTE_TIMEOUT_MS     1000
#define XMODEM_WRITE_TIMEOUT_MS    100
#define XMODEM_POLL_MS             50
#define XMODEM_DRAIN_QUIET_MS      100
#define XMODEM_DRAIN_MAX_MS        2000
#define XMODEM_ERROR_QUIET_MS      1000
#define XMODEM_ERROR_MAX_MS        10000
#define XMODEM_COMPLETION_MS       10000
#define XMODEM_COMPLETION_IDLE_MS  3000

static uint8_t xmodemBlock[1024];

typedef struct {
    uint8_t expectedNumber;
    uint32_t errors;
    uint32_t startErrors;
    bool started;
} xmodemState_t;

static void xmodemWriteByte(serialPort_t *port, uint8_t ch)
{
    const timeMs_t start = millis();
    while (serialTxBytesFree(port) < 1) {
        if ((uint32_t)(millis() - start) >= XMODEM_WRITE_TIMEOUT_MS) {
            // Do not stall the receiver (or its cleanup path) on a host that
            // stopped reading; drop the byte and let the protocol recover.
            return;
        }
    }
    serialWriteBufBlockingShim(port, &ch, 1);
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

typedef enum {
    XMODEM_BLOCK_OK,
    XMODEM_BLOCK_BAD,
    XMODEM_BLOCK_PARTIAL,
} xmodemBlockResult_t;

static xmodemBlockResult_t xmodemReadBlock(serialPort_t *port, uint32_t dataSize, uint8_t *block, uint8_t *number)
{
    uint8_t complement;
    uint8_t crcBytes[2];
    if (!serialReadTimeout(port, number, XMODEM_BYTE_TIMEOUT_MS) ||
        !serialReadTimeout(port, &complement, XMODEM_BYTE_TIMEOUT_MS)) {
        return XMODEM_BLOCK_PARTIAL;
    }
    for (uint32_t i = 0; i < dataSize; i++) {
        if (!serialReadTimeout(port, &block[i], XMODEM_BYTE_TIMEOUT_MS)) {
            return XMODEM_BLOCK_PARTIAL;
        }
    }
    if (!serialReadTimeout(port, &crcBytes[0], XMODEM_BYTE_TIMEOUT_MS) ||
        !serialReadTimeout(port, &crcBytes[1], XMODEM_BYTE_TIMEOUT_MS)) {
        return XMODEM_BLOCK_PARTIAL;
    }
    if (complement != (uint8_t)(~*number)) {
        return XMODEM_BLOCK_BAD;
    }
    const uint16_t crc = ((uint16_t)crcBytes[0] << 8) | crcBytes[1];
    return crc == crc16_ccitt_update(0, block, dataSize) ? XMODEM_BLOCK_OK : XMODEM_BLOCK_BAD;
}

// A timed-out or damaged block can still have bytes in flight; discard them
// until the line has been quiet for a bounded interval so they are not parsed
// as control bytes (0x18 payload bytes would otherwise cancel the transfer)
// before sending NAK.
static void xmodemDrain(serialPort_t *port)
{
    const timeMs_t start = millis();
    timeMs_t lastByte = start;
    while ((uint32_t)(millis() - start) < XMODEM_DRAIN_MAX_MS) {
        const uint32_t pending = serialRxBytesWaiting(port);
        if (pending) {
            for (uint32_t i = 0; i < pending; i++) {
                (void)serialRead(port);
            }
            lastByte = millis();
        } else if ((uint32_t)(millis() - lastByte) >= XMODEM_DRAIN_QUIET_MS) {
            break;
        }
    }
}

static void xmodemCancel(serialPort_t *port)
{
    xmodemWriteByte(port, XMODEM_CAN);
    xmodemWriteByte(port, XMODEM_CAN);
}

// Count a retryable error and send the protocol reply; returns false after the
// limit has been reached. The caller runs the shared error cleanup.
static bool xmodemRetry(serialPort_t *port, uint32_t *errors, uint32_t limit, uint8_t reply)
{
    if (++(*errors) >= limit) {
        return false;
    }
    xmodemWriteByte(port, reply);
    return true;
}

static otaResult_t xmodemHandleBlock(serialPort_t *port, uint8_t startByte, xmodemState_t *state)
{
    const uint32_t dataSize = (startByte == XMODEM_STX) ? 1024u : 128u;
    uint8_t number;
    const xmodemBlockResult_t blockResult = xmodemReadBlock(port, dataSize, xmodemBlock, &number);
    if (blockResult != XMODEM_BLOCK_OK) {
        if (blockResult == XMODEM_BLOCK_PARTIAL || blockResult == XMODEM_BLOCK_BAD) {
            xmodemDrain(port);
        }
        if (!xmodemRetry(port, &state->errors, XMODEM_MAX_ERRORS, XMODEM_NAK)) {
            return OTA_RESULT_TRANSFER_ERRORS;
        }
        return OTA_RESULT_OK;
    }
    if (state->started && number == (uint8_t)(state->expectedNumber - 1)) {
        // Retransmission of the block already accepted because an ACK was lost.
        xmodemWriteByte(port, XMODEM_ACK);
        return OTA_RESULT_OK;
    }
    if (number != state->expectedNumber) {
        if (!xmodemRetry(port, &state->errors, XMODEM_MAX_ERRORS, XMODEM_NAK)) {
            return OTA_RESULT_TRANSFER_ERRORS;
        }
        return OTA_RESULT_OK;
    }
    const otaResult_t result = otaPlatformWrite(xmodemBlock, dataSize);
    if (result != OTA_RESULT_OK) {
        return result;
    }
    state->errors = 0;
    state->started = true;
    state->expectedNumber++;
    xmodemWriteByte(port, XMODEM_ACK);
    return OTA_RESULT_OK;
}

// Finalize before the terminal ACK so the sender never reports success for an
// image the bootloader will reject. After a successful ACK, keep a bounded
// completion state: if the ACK was lost the sender retries EOT (0x04), which
// the interactive CLI would otherwise treat as Ctrl-D and reboot. Re-ACK EOTs
// without finalizing the image a second time. The re-ACK stops after 3 s
// without input (XMODEM_COMPLETION_IDLE_MS); the image is already selected at
// that time, so a later sender retry only risks a CLI reboot, not a lost update.
static otaResult_t xmodemFinish(serialPort_t *port)
{
    const otaResult_t result = otaPlatformFinish();
    if (result != OTA_RESULT_OK) {
        return result;
    }
    xmodemWriteByte(port, XMODEM_ACK);

    const timeMs_t start = millis();
    timeMs_t lastActivity = start;
    while ((uint32_t)(millis() - start) < XMODEM_COMPLETION_MS &&
           (uint32_t)(millis() - lastActivity) < XMODEM_COMPLETION_IDLE_MS) {
        uint8_t c;
        if (serialReadTimeout(port, &c, XMODEM_POLL_MS)) {
            if (c == XMODEM_EOT) {
                xmodemWriteByte(port, XMODEM_ACK);
                lastActivity = millis();
            } else if (c == XMODEM_CAN || c == XMODEM_CTRL_C) {
                break;
            }
        }
    }
    return OTA_RESULT_OK;
}

// Common cleanup for every error return. Send CAN CAN, discard whatever the
// sender keeps transmitting, and repeat CAN CAN for each new group of bytes.
// Give up after roughly 1 s without input or 10 s in total. No ACK is sent, so
// a sender that does not stop on CAN after EOT cannot leave bytes for the CLI
// to interpret as Ctrl-D, and the error text stays on screen.
static void xmodemErrorCleanup(serialPort_t *port)
{
    xmodemCancel(port);
    const timeMs_t start = millis();
    timeMs_t lastInput = start;
    while ((uint32_t)(millis() - start) < XMODEM_ERROR_MAX_MS) {
        const uint32_t pending = serialRxBytesWaiting(port);
        if (pending) {
            for (uint32_t i = 0; i < pending; i++) {
                (void)serialRead(port);
            }
            lastInput = millis();
            xmodemCancel(port);
        } else if ((uint32_t)(millis() - lastInput) >= XMODEM_ERROR_QUIET_MS) {
            break;
        }
    }
}

otaResult_t otaXmodemReceive(serialPort_t *port)
{
    xmodemState_t state = {
        .expectedNumber = 1,
        .errors = 0,
        .startErrors = 0,
        .started = false,
    };
    otaResult_t result = OTA_RESULT_OK;
    timeMs_t lastActivity = millis();
    xmodemWriteByte(port, XMODEM_CRC);

    for (;;) {
        uint8_t c;
        if (!serialReadTimeout(port, &c, XMODEM_POLL_MS)) {
            if ((uint32_t)(millis() - lastActivity) < XMODEM_IDLE_MS) {
                continue;
            }
            lastActivity = millis();
            const uint32_t limit = state.started ? XMODEM_MAX_ERRORS : XMODEM_START_RETRIES;
            const uint8_t reply = state.started ? XMODEM_NAK : XMODEM_CRC;
            uint32_t *errors = state.started ? &state.errors : &state.startErrors;
            if (!xmodemRetry(port, errors, limit, reply)) {
                result = OTA_RESULT_TIMEOUT;
                break;
            }
            continue;
        }
        lastActivity = millis();

        if (c == XMODEM_EOT) {
            if (!state.started) {
                // Empty transfer: do not finalize a sector that was never started.
                result = OTA_RESULT_SIZE;
                break;
            }
            result = xmodemFinish(port);
            break;
        }
        if (c == XMODEM_CAN || c == XMODEM_CTRL_C) {
            result = OTA_RESULT_CANCELLED;
            break;
        }
        if (c == XMODEM_SOH || c == XMODEM_STX) {
            result = xmodemHandleBlock(port, c, &state);
            if (result != OTA_RESULT_OK) {
                break;
            }
            continue;
        }

        // Unknown byte, typically from a damaged start byte. Drop the rest of
        // the damaged block before deciding whether to ask for a retry.
        xmodemDrain(port);
        if (state.started) {
            if (!xmodemRetry(port, &state.errors, XMODEM_MAX_ERRORS, XMODEM_NAK)) {
                result = OTA_RESULT_TRANSFER_ERRORS;
                break;
            }
        }
    }

    if (result != OTA_RESULT_OK) {
        xmodemErrorCleanup(port);
        otaPlatformAbort();
    }
    return result;
}

#endif
