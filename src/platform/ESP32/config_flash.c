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

#include <string.h>

#include "platform.h"

#include "drivers/system.h"
#include "config/config_streamer.h"

#if defined(CONFIG_IN_FLASH)

#if defined(ESP32S3)

#include "platform/flash_rom.h"

#include "soc/ext_mem_defs.h"

// ESP32-S3 persistent config in the on-board SPI flash.
//
// Reads are memory-mapped: config_eeprom.c dereferences &__config_start directly,
// so the config region must appear as plain CPU-readable bytes. configFlashInit()
// maps it into the byte-accessible DROM window (0x3C000000) through the flash MMU
// (link/esp32s3.ld points __config_start/__config_end there). It MUST be the DROM
// window - byte reads from the IROM window (0x42000000) fault.
//
// Writes go through the ROM SPI-flash driver with the caches suspended (see
// flash_rom_esp32.c); the config streamer hands over 32-byte words, so each call
// erases the sector the first time it is touched and programs the word.
//
// NOTE: the ROM SPI-flash routines use the chip descriptor g_rom_flashchip which the
// ROM keeps in the top of DRAM; link/esp32s3.ld reserves that region so the stack
// cannot clobber it - otherwise these routines hang in their status-poll.

#define CONFIG_FLASH_OFFSET    0x00210000u   // flash offset, just past the two 1 MB app slots
#define CONFIG_FLASH_VADDR     (SOC_MMU_DBUS_VADDR_BASE + CONFIG_FLASH_OFFSET)

// Memory-mapped (DROM) config address -> raw flash offset.
#define FLASH_ADDR_TO_OFFSET(addr)  ((uint32_t)((uintptr_t)(addr) - SOC_MMU_DBUS_VADDR_BASE))

static uint32_t lastErasedSector = UINT32_MAX;

void configUnlock(void)
{
    lastErasedSector = UINT32_MAX;
}

configStreamerResult_e configLock(void)
{
    // NOOP - the ROM flash API needs no locking.
    return CONFIG_RESULT_SUCCESS;
}

void configClearFlags(void)
{
    lastErasedSector = UINT32_MAX;
}

// Map the config region (flash page CONFIG_FLASH_OFFSET>>16) into the DROM window at
// CONFIG_FLASH_VADDR so the memory-mapped reads in config_eeprom.c resolve to flash.
// Called once from initEEPROM() before the first config read. The target MMU entry is
// unused by the app (it occupies entries 0..6), so writing it disturbs no live mapping
// and needs no cache suspend; just invalidate the range afterwards so the first read
// fetches fresh flash rather than a stale cache line.
void configFlashInit(void)
{
    esp32FlashRomMapPage(CONFIG_FLASH_VADDR, CONFIG_FLASH_OFFSET >> 16);
}

configStreamerResult_e configWriteWord(uintptr_t address, config_streamer_buffer_type_t *buffer)
{
    const uint32_t flashOffset = FLASH_ADDR_TO_OFFSET(address);
    const uint32_t sector = flashOffset / FLASH_SECTOR_SIZE;
    configStreamerResult_e result = CONFIG_RESULT_SUCCESS;

    if (sector != lastErasedSector) {
        if (esp32FlashRomEraseSector(sector)) {
            lastErasedSector = sector;
        } else {
            result = CONFIG_RESULT_FAILURE;
        }
    }
    if (result == CONFIG_RESULT_SUCCESS) {
        if (!esp32FlashRomWrite(flashOffset, buffer, CONFIG_STREAMER_BUFFER_SIZE)) {
            result = CONFIG_RESULT_FAILURE;
        }
    }
    if (result == CONFIG_RESULT_SUCCESS) {
        // writeConfigToEEPROM() re-reads the config memory-mapped right after the
        // write (isEEPROMStructureValid); invalidate so it sees the new bytes.
        esp32FlashRomCacheInvalidate(SOC_MMU_DBUS_VADDR_BASE + flashOffset, CONFIG_STREAMER_BUFFER_SIZE);
    }

    return result;
}

#else // CONFIG_IN_FLASH but not ESP32S3

// Other ESP32 families are headed for CONFIG_IN_FLASH too, but the self-program
// path (cache/MMU and flash-controller handling) is per-chip and only ESP32S3 is
// brought up so far. Provide linkable placeholders so those targets still build
// the same single bootable image; the real per-chip implementation lands when the
// chip is brought up. configWriteWord reports failure rather than silently losing
// a save, and configFlashInit is a no-op (the memory-mapped reads resolve through
// the linker's __config_start as on other targets).
void configUnlock(void) { }
configStreamerResult_e configLock(void) { return CONFIG_RESULT_SUCCESS; }
void configClearFlags(void) { }
void configFlashInit(void) { }

configStreamerResult_e configWriteWord(uintptr_t address, config_streamer_buffer_type_t *buffer)
{
    (void)address;
    (void)buffer;
    return CONFIG_RESULT_FAILURE;
}

#endif // ESP32S3

#endif // CONFIG_IN_FLASH
