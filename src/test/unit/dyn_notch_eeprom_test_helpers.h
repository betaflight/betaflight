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

// Shared by the dyn notch persistence tests: a RAM config area, a config_streamer
// that writes into it, and a builder for EEPROM images "written by another firmware".
// Image format as in config/config_eeprom.c: header, records, footer, inverted BE CRC.

#pragma once

#include <stdint.h>
#include <string.h>

extern "C" {
    #include "platform.h"
    #include "common/crc.h"
    #include "config/config_eeprom.h"
    #include "config/config_streamer.h"
    #include "drivers/system.h"
}

#define DYN_NOTCH_TEST_EEPROM_SIZE 4096

extern "C" {
uint8_t eepromTestData[DYN_NOTCH_TEST_EEPROM_SIZE];

// config_streamer writing straight into eepromTestData
void config_streamer_init(config_streamer_t *c) { memset(c, 0, sizeof(*c)); }
void config_streamer_start(config_streamer_t *c, uintptr_t base, size_t size)
{
    c->address = base;
    c->size = (int)size;
    c->err = CONFIG_RESULT_SUCCESS;
    memset((void *)base, 0xFF, size);   // erased flash
}
configStreamerResult_e config_streamer_write(config_streamer_t *c, const uint8_t *p, size_t size)
{
    memcpy((void *)c->address, p, size);
    c->address += size;
    return CONFIG_RESULT_SUCCESS;
}
configStreamerResult_e config_streamer_flush(config_streamer_t *c) { UNUSED(c); return CONFIG_RESULT_SUCCESS; }
configStreamerResult_e config_streamer_finish(config_streamer_t *c) { UNUSED(c); return CONFIG_RESULT_SUCCESS; }
configStreamerResult_e config_streamer_status(config_streamer_t *c) { UNUSED(c); return CONFIG_RESULT_SUCCESS; }

bool dynNotchTestFailureModeCalled = false;
void failureMode(failureMode_e mode) { UNUSED(mode); dynNotchTestFailureModeCalled = true; }
}

// Builds an EEPROM image record by record, the way another firmware would have saved it.
class EepromImage {
public:
    EepromImage()
    {
        memset(eepromTestData, 0xFF, sizeof(eepromTestData));
        at = 0;
        const uint8_t header[2] = { EEPROM_CONF_VERSION, 0xBE };
        put(header, sizeof(header));
    }

    void addRecord(uint16_t pgn, uint8_t version, const void *payload, uint16_t payloadSize)
    {
        const uint16_t size = 6 + payloadSize;  // sizeof(configRecord_t) is 6 (packed)
        uint8_t rec[6] = {
            (uint8_t)(size & 0xFF), (uint8_t)(size >> 8),
            (uint8_t)(pgn & 0xFF), (uint8_t)(pgn >> 8),
            version, 0 /* CR_CLASSICATION_SYSTEM */
        };
        put(rec, sizeof(rec));
        put(payload, payloadSize);
    }

    void finish(void)
    {
        const uint8_t footer[2] = { 0, 0 };
        put(footer, sizeof(footer));
        uint16_t crc = crc16_ccitt_update(0xFFFF, eepromTestData, at);
        const uint16_t inverted = ~(((crc & 0xFF) << 8) | (crc >> 8));
        put(&inverted, sizeof(inverted));
    }

private:
    void put(const void *p, int n) { memcpy(&eepromTestData[at], p, n); at += n; }
    int at;
};
