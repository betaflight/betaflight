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
#include <strings.h>

#include "platform.h"

#include "pg/pg.h"

#include "cli/settings_value.h"

const clivalue_t *settingFind(const char *name)
{
    for (unsigned i = 0; i < valueTableEntryCount; i++) {
        if (strcasecmp(name, valueTable[i].name) == 0) {
            return &valueTable[i];
        }
    }
    return NULL;
}

#if ENABLE_CLI_ABSENT_SETTINGS
// FNV-1a of the lower case name, folded to 16 bit. src/utils/gen-settings-absent.py
// calculates the same hash for absentSettingHashes[].
uint16_t settingNameHash(const char *name, size_t length)
{
    uint32_t hash = 0x811C9DC5;
    for (size_t i = 0; i < length; i++) {
        char ch = name[i];
        if (ch >= 'A' && ch <= 'Z') {
            ch += 'a' - 'A';
        }
        hash ^= (uint8_t)ch;
        hash *= 0x01000193;
    }
    const uint16_t folded = (hash ^ (hash >> 16)) & 0xFFFF;
    return folded ? folded : 1;
}

// True if name is a setting of Betaflight that this build does not have.
// Two names can have the same hash, so an unknown name can also give true.
bool settingIsAbsent(const char *name, size_t length)
{
    const uint16_t hash = settingNameHash(name, length);
    for (const uint16_t *entry = absentSettingHashes; *entry; entry++) {
        if (*entry == hash) {
            return true;
        }
    }
    return false;
}
#endif

bool settingIsNumeric(const clivalue_t *var)
{
    const uint16_t section = var->type & VALUE_SECTION_MASK;
    if (section != MASTER_VALUE && section != HARDWARE_VALUE) {
        return false;
    }
    switch (var->type & VALUE_MODE_MASK) {
    case MODE_DIRECT:
    case MODE_LOOKUP:
    case MODE_BITSET:
        return true;
    default:
        return false;
    }
}

void settingGetRange(const clivalue_t *var, int64_t *min, int64_t *max)
{
    switch (var->type & VALUE_MODE_MASK) {
    case MODE_LOOKUP:
        *min = 0;
        *max = (int64_t)lookupTables[var->config.lookup.tableIndex].valueCount - 1;
        return;
    case MODE_BITSET:
        *min = 0;
        *max = 1;
        return;
    default:
        break;
    }

    switch (var->type & VALUE_TYPE_MASK) {
    case VAR_UINT8:
    case VAR_UINT16:
        *min = var->config.minmaxUnsigned.min;
        *max = var->config.minmaxUnsigned.max;
        break;
    case VAR_UINT32:
        *min = 0;
        *max = var->config.u32Max;
        break;
    case VAR_INT32:
        *min = -(int64_t)var->config.d32Max;
        *max = var->config.d32Max;
        break;
    default:
        *min = var->config.minmax.min;
        *max = var->config.minmax.max;
        break;
    }
}

static void *settingPointer(const clivalue_t *var)
{
    const pgRegistry_t *rec = pgFind(var->pgn);
    return rec ? rec->address + var->offset : NULL;
}

static int64_t readRaw(const clivalue_t *var, const void *ptr)
{
    switch (var->type & VALUE_TYPE_MASK) {
    case VAR_UINT8:
        return *(const uint8_t *)ptr;
    case VAR_INT8:
        return *(const int8_t *)ptr;
    case VAR_UINT16:
        return *(const uint16_t *)ptr;
    case VAR_INT16:
        return *(const int16_t *)ptr;
    case VAR_UINT32:
        return *(const uint32_t *)ptr;
    case VAR_INT32:
    default:
        return *(const int32_t *)ptr;
    }
}

static void writeRaw(const clivalue_t *var, void *ptr, int64_t value)
{
    switch (var->type & VALUE_TYPE_MASK) {
    case VAR_UINT8:
        *(uint8_t *)ptr = (uint8_t)value;
        break;
    case VAR_INT8:
        *(int8_t *)ptr = (int8_t)value;
        break;
    case VAR_UINT16:
        *(uint16_t *)ptr = (uint16_t)value;
        break;
    case VAR_INT16:
        *(int16_t *)ptr = (int16_t)value;
        break;
    case VAR_UINT32:
        *(uint32_t *)ptr = (uint32_t)value;
        break;
    case VAR_INT32:
    default:
        *(int32_t *)ptr = (int32_t)value;
        break;
    }
}

bool settingGetValue(const clivalue_t *var, int64_t *value)
{
    const void *ptr = settingIsNumeric(var) ? settingPointer(var) : NULL;
    if (!ptr) {
        return false;
    }
    const int64_t raw = readRaw(var, ptr);
    *value = ((var->type & VALUE_MODE_MASK) == MODE_BITSET) ? (raw >> var->config.bitpos) & 1 : raw;
    return true;
}

bool settingSetValue(const clivalue_t *var, int64_t value)
{
    void *ptr = settingIsNumeric(var) ? settingPointer(var) : NULL;
    if (!ptr) {
        return false;
    }
    int64_t min, max;
    settingGetRange(var, &min, &max);
    if (value < min || value > max) {
        return false;
    }

    switch (var->type & VALUE_MODE_MASK) {
    case MODE_LOOKUP:
        if (!lookupTables[var->config.lookup.tableIndex].values[value]) {
            return false;
        }
        break;
    case MODE_BITSET: {
        const uint32_t mask = 1U << var->config.bitpos;
        const uint32_t raw = (uint32_t)readRaw(var, ptr);
        value = value ? (raw | mask) : (raw & ~mask);
        break;
    }
    default:
        break;
    }
    writeRaw(var, ptr, value);
    return true;
}
