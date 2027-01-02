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

// TODO: potentially move sdcard and external flash also
bool loadEEPROMFromFile(void);

#if ENABLE_EEPROM_GROUP_RECOVERY
#include "config/config.h"

void reportEEPROMReset(configResetReason_e reason);
void reportEEPROMGroupReset(const pgRegistry_t *reg, uint8_t version, uint16_t size);
void reportEEPROMGroupMissing(uint16_t pgn);
#endif
