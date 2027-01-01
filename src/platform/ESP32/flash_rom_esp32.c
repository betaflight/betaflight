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

#include "platform.h"

#include "platform/flash_rom.h"

#if defined(ESP32S3)

#include "esp_rom_spiflash.h"

#include "soc/ext_mem_defs.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#include "soc/extmem_reg.h"

// ESP32-S3 SPI flash programming through the mask ROM driver.
//
// While the SPI-flash controller is erasing/programming it cannot service
// execute-in-place (XIP) fetches, so the operation runs with the CPU caches
// suspended; every instruction and datum touched in that window must live in
// IRAM or ROM (never flash). Core 1 (APP_CPU) also runs from flash XIP and is
// stalled for the duration, and interrupts are disabled.
//
// NOTE: the ROM SPI-flash routines use the chip descriptor g_rom_flashchip which
// the ROM keeps in the top of DRAM; link/esp32s3.ld reserves that region so the
// stack cannot clobber it - otherwise these routines hang in their status-poll.

// Autoload-enable bit passed to Cache_Resume_I/DCache (CACHE_LL_L1_*CACHE_AUTOLOAD).
#define CACHE_L1_AUTOLOAD      (1u << 2)

// IRAM placement. Literals follow the code into the section via the toolchain's
// -mtext-section-literals; noinline stops LTO folding this into a flash-resident
// caller (which would silently move it out of IRAM and fault with the cache down).
#define FLASH_ROM_IRAM  __attribute__((noinline, section(".iram1.flash_rom")))

// ROM cache helpers. The plain Cache_Suspend_I/DCache symbols are IDF C wrappers
// (in an esp_rom patch we don't compile) around these rom_-prefixed ROM entries;
// the only thing the wrapper adds is the post-suspend "wait idle" poll, which we
// replicate below (the S3 ROM suspend returns before the cache is actually idle -
// ESP_ROM_HAS_CACHE_SUSPEND_WAITI_BUG). Resume/Invalidate are real ROM symbols
// provided by esp32s3.rom.ld.
extern uint32_t rom_Cache_Suspend_ICache(void);
extern uint32_t rom_Cache_Suspend_DCache(void);
extern void     Cache_Resume_ICache(uint32_t autoload);
extern void     Cache_Resume_DCache(uint32_t autoload);
extern int      Cache_Invalidate_Addr(uint32_t addr, uint32_t size);

// In the ROM (esp32s3.rom.ld) but not prototyped in esp_rom_spiflash.h: clears any
// flash block-protection bits so erase/program take effect.
extern esp_rom_spiflash_result_t esp_rom_spiflash_unlock(void);

static bool flashUnlocked = false;

static FLASH_ROM_IRAM uint32_t flashSuspend(void)
{
    uint32_t ps;
    __asm__ volatile ("rsil %0, 15" : "=r"(ps));

    // Stall core 1 (write the 0x86 stall token, split across the two RTC fields).
    SET_PERI_REG_BITS(RTC_CNTL_SW_CPU_STALL_REG, RTC_CNTL_SW_STALL_APPCPU_C1_V, 0x21, RTC_CNTL_SW_STALL_APPCPU_C1_S);
    SET_PERI_REG_BITS(RTC_CNTL_OPTIONS0_REG,     RTC_CNTL_SW_STALL_APPCPU_C0_V, 0x2,  RTC_CNTL_SW_STALL_APPCPU_C0_S);

    // Suspend the caches (XIP off) and wait for them to go idle (S3 ROM erratum).
    rom_Cache_Suspend_ICache();
    while (((READ_PERI_REG(EXTMEM_CACHE_STATE_REG) >> EXTMEM_ICACHE_STATE_S) & EXTMEM_ICACHE_STATE) != 1) { }
    rom_Cache_Suspend_DCache();
    while (((READ_PERI_REG(EXTMEM_CACHE_STATE_REG) >> EXTMEM_DCACHE_STATE_S) & EXTMEM_DCACHE_STATE) != 1) { }

    // Clear any flash block-protection bits once (persists in the status register).
    if (!flashUnlocked) {
        flashUnlocked = (esp_rom_spiflash_unlock() == ESP_ROM_SPIFLASH_RESULT_OK);
    }

    return ps;
}

static FLASH_ROM_IRAM void flashResume(uint32_t ps)
{
    Cache_Resume_DCache(CACHE_L1_AUTOLOAD);
    Cache_Resume_ICache(CACHE_L1_AUTOLOAD);

    // Un-stall core 1 (clear both stall fields).
    CLEAR_PERI_REG_MASK(RTC_CNTL_OPTIONS0_REG,     RTC_CNTL_SW_STALL_APPCPU_C0_M);
    CLEAR_PERI_REG_MASK(RTC_CNTL_SW_CPU_STALL_REG, RTC_CNTL_SW_STALL_APPCPU_C1_M);

    __asm__ volatile ("wsr.ps %0; rsync" :: "r"(ps) : "memory");
}

FLASH_ROM_IRAM bool esp32FlashRomEraseSector(uint32_t sector)
{
    const uint32_t ps = flashSuspend();
    const bool ok = (esp_rom_spiflash_erase_sector(sector) == ESP_ROM_SPIFLASH_RESULT_OK);
    flashResume(ps);
    return ok;
}

FLASH_ROM_IRAM bool esp32FlashRomWrite(uint32_t offset, const void *data, uint32_t len)
{
    const uint32_t ps = flashSuspend();
    const bool ok = (esp_rom_spiflash_write(offset, (const uint32_t *)data, (int32_t)len) == ESP_ROM_SPIFLASH_RESULT_OK);
    flashResume(ps);
    return ok;
}

void esp32FlashRomCacheInvalidate(uint32_t vaddr, uint32_t size)
{
    Cache_Invalidate_Addr(vaddr, size);
}

void esp32FlashRomMapPage(uint32_t vaddr, uint32_t flashPage)
{
    const uint32_t entry = (vaddr >> 16) & (SOC_MMU_ENTRY_NUM - 1u);
    *(volatile uint32_t *)(DR_REG_MMU_TABLE + entry * 4u) = flashPage;
    __asm__ volatile ("memw" ::: "memory");
    esp32FlashRomCacheInvalidate(vaddr, FLASH_MMU_PAGE_SIZE);
}

#endif
