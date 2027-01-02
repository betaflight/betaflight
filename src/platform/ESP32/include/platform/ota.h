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

#pragma once

#include <stdint.h>
#include <stdbool.h>

#define OTA_SLOT_NONE (-1)

typedef struct {
    int8_t runningSlot;     // slot the running image was booted from, OTA_SLOT_NONE if unknown
    int8_t nextSlot;        // slot the next image is written to and booted from, OTA_SLOT_NONE if none
    uint32_t slotSize;      // bytes available in the next slot
} otaSlotInfo_t;

typedef enum {
    OTA_RESULT_OK = 0,
    OTA_RESULT_UNSUPPORTED,
    OTA_RESULT_NO_SLOT,
    OTA_RESULT_SIZE,
    OTA_RESULT_FLASH,
    OTA_RESULT_IMAGE_HEADER,
    OTA_RESULT_IMAGE_CHECKSUM,
    OTA_RESULT_BOOT_PARTITION,
    // Transfer results reported by the XMODEM receiver, not by the platform.
    OTA_RESULT_CANCELLED,
    OTA_RESULT_TIMEOUT,
    OTA_RESULT_TRANSFER_ERRORS,
} otaResult_t;

// Report the running slot and the slot the next image would be written to.
bool otaPlatformGetSlotInfo(otaSlotInfo_t *info);

// Start an update into the next slot and report that slot in info.
otaResult_t otaPlatformBegin(otaSlotInfo_t *info);

// Append image bytes to the update; the platform buffers whole flash sectors,
// erases them, and programs them. Data must be in DRAM (not flash).
otaResult_t otaPlatformWrite(const void *data, uint32_t len);

// Pad and program the last sector, validate the image written so far and switch
// the boot slot to it.
otaResult_t otaPlatformFinish(void);

// Drop an in-progress update; the target slot content is left as is.
void otaPlatformAbort(void);
