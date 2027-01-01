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
#include <string.h>

extern "C" {
    #include "platform.h"

    #include "drivers/io.h"
    #include "drivers/pinio.h"
    #include "msp/msp_box.h"
    #include "pg/pg.h"
    #include "pg/pinio.h"
    #include "pg/piniobox.h"

    extern const pgRegistry_t pinioConfig_Registry;
    extern const pgRegistry_t pinioBoxConfig_Registry;
}

#include "gtest/gtest.h"

// The test Makefile sets PINIO_COUNT to 6, which is not a multiple of 4,
// and sets the defaults of output 5 and 6.
#define GUARD_VALUE 0xA5

// The bytes after the group show a write past its end
template <typename T>
struct guarded_t {
    T config;
    uint8_t guard[8];
};

template <typename T>
static void resetWithGuard(const pgRegistry_t &registry, guarded_t<T> &guarded)
{
    ASSERT_EQ(sizeof(T), pgSize(&registry));
    memset(&guarded, GUARD_VALUE, sizeof(guarded));
    registry.reset.fn(&guarded.config);
}

template <typename T>
static void expectGuardUnchanged(const guarded_t<T> &guarded)
{
    for (unsigned i = 0; i < sizeof(guarded.guard); i++) {
        EXPECT_EQ(GUARD_VALUE, guarded.guard[i]) << "guard byte " << i;
    }
}

TEST(PinioPgTest, PinAndConfigDefaultsFollowPinioCount)
{
    guarded_t<pinioConfig_t> guarded;
    resetWithGuard(pinioConfig_Registry, guarded);

    const ioTag_t expectedIoTag[PINIO_COUNT] = { IO_TAG_NONE, IO_TAG_NONE, IO_TAG_NONE, IO_TAG_NONE, IO_TAG(PINIO5_PIN), IO_TAG_NONE };
    const uint8_t expectedConfig[PINIO_COUNT] = {
        PINIO_CONFIG_MODE_OUT_PP, PINIO_CONFIG_MODE_OUT_PP, PINIO_CONFIG_MODE_OUT_PP, PINIO_CONFIG_MODE_OUT_PP,
        PINIO_CONFIG_MODE_OUT_PP, PINIO6_CONFIG,
    };
    for (unsigned i = 0; i < PINIO_COUNT; i++) {
        EXPECT_EQ(expectedIoTag[i], guarded.config.ioTag[i]) << "output " << i + 1;
        EXPECT_EQ(expectedConfig[i], guarded.config.config[i]) << "output " << i + 1;
    }
    expectGuardUnchanged(guarded);
}

TEST(PinioPgTest, BoxDefaultsFollowPinioCount)
{
    guarded_t<pinioBoxConfig_t> guarded;
    resetWithGuard(pinioBoxConfig_Registry, guarded);

    const uint8_t expectedBox[PINIO_COUNT] = { PERMANENT_ID_NONE, PINIO2_BOX, PERMANENT_ID_NONE, PERMANENT_ID_NONE, PINIO5_BOX, PINIO6_BOX };
    for (unsigned i = 0; i < PINIO_COUNT; i++) {
        EXPECT_EQ(expectedBox[i], guarded.config.permanentId[i]) << "output " << i + 1;
    }
    expectGuardUnchanged(guarded);
}
