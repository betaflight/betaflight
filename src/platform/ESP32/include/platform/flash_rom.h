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

// Raw SPI flash erase/program through the mask ROM driver, for regions the
// firmware writes at runtime (persistent config, OTA image slot). On ESP32-S3
// the caches are suspended for the duration of the operation, so the code runs
// from IRAM and only touches data in DRAM (the caller's buffer must be in DRAM
// too - it is read with the flash mapping out of service).
bool esp32FlashRomEraseSector(uint32_t sector);
bool esp32FlashRomWrite(uint32_t offset, const void *data, uint32_t len);

// Drop cached lines for a mapped flash range so following reads fetch the
// newly written bytes.
void esp32FlashRomCacheInvalidate(uint32_t vaddr, uint32_t size);
