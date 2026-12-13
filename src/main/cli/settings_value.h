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

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "cli/settings.h"

const clivalue_t *settingFind(const char *name);
bool settingIsNumeric(const clivalue_t *var);
void settingGetRange(const clivalue_t *var, int64_t *min, int64_t *max);
bool settingGetValue(const clivalue_t *var, int64_t *value);
bool settingSetValue(const clivalue_t *var, int64_t value);
#ifdef USE_CLI_ABSENT_SETTINGS
uint16_t settingNameHash(const char *name, size_t length);
bool settingIsAbsent(const char *name, size_t length);
#endif
