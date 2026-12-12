/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#include <stdint.h>

#include "platform.h"

#include "pg/pg.h"

#define DYN_NOTCH_Q_MIN 1
#define DYN_NOTCH_Q_MAX 1000
#define DYN_NOTCH_MIN_HZ_MIN 20
#define DYN_NOTCH_MIN_HZ_MAX 250
#define DYN_NOTCH_MAX_HZ_MIN 200
#define DYN_NOTCH_MAX_HZ_MAX 1000

#define DYN_NOTCH_GROUP_COUNT 2

typedef enum {
    DYN_NOTCH_MODE_STANDARD = 0,
    DYN_NOTCH_MODE_CUSTOM,
    DYN_NOTCH_MODE_COUNT
} dynNotchMode_e;

typedef struct dynNotchGroupConfig_s {
    uint16_t min_hz;
    uint16_t max_hz;
    uint16_t q;       // Q * 100, same scale as dyn_notch_q
    uint8_t  count;   // notches per axis in this group, 0 = group off
} dynNotchGroupConfig_t;

// The first 8 bytes are the stock layout and must not change.
// Custom Dynamic Notch fields are appended after them WITHOUT bumping the PG version:
// pgLoad() resets to defaults and then copies MIN(stored, current) bytes, so
// - an 8-byte record written by stock firmware loads fine (custom fields get defaults);
// - stock firmware reading a longer record from this build takes only the first 8 bytes.
// A separate PG is not an option: loadEEPROM() reports failure for any registered PG
// without a stored record, and init.c then resets the whole configuration.
typedef struct dynNotchConfig_s
{
    uint16_t dyn_notch_min_hz;
    uint16_t dyn_notch_max_hz;
    uint16_t dyn_notch_q;
    uint8_t  dyn_notch_count;
#ifdef USE_DYN_NOTCH_CUSTOM
    uint8_t  reserved0;         // padding byte of the stock layout: content of stock records is undefined, never use
    uint8_t  dyn_notch_mode;    // dynNotchMode_e
    uint8_t  reserved1;
    dynNotchGroupConfig_t dyn_notch_group[DYN_NOTCH_GROUP_COUNT];
#endif
} dynNotchConfig_t;

PG_DECLARE(dynNotchConfig_t, dynNotchConfig);
