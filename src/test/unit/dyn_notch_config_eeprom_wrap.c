/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that they will be
 * useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

// Builds the real config/config_eeprom.c (loadEEPROM, isEEPROMStructureValid,
// writeConfigToEEPROM) for host tests, with the config area mapped to a RAM buffer.

#include <stdint.h>

#define DYN_NOTCH_TEST_EEPROM_SIZE 4096
extern uint8_t eepromTestData[DYN_NOTCH_TEST_EEPROM_SIZE];

#define __config_start (eepromTestData[0])
#define __config_end (eepromTestData[DYN_NOTCH_TEST_EEPROM_SIZE])

#include "config/config_eeprom.c"
