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
#include <string.h>

extern "C" {
    #include "platform.h"

    #include "common/time.h"
    #include "drivers/io.h"
    #include "drivers/pinio.h"
    #include "fc/rc_modes.h"
    #include "io/piniobox.h"
    #include "msp/msp_box.h"
    #include "pg/pinio.h"
    #include "pg/piniobox.h"
    #include "scheduler/scheduler.h"
}

#include "gtest/gtest.h"

static bool pinLevel[PINIO_COUNT];
static bool user1Active;
static bool taskEnabled;
static const box_t user1Box = { "USER1", BOXUSER1, 40 };

static int pinIndex(IO_t io) { return (int)(intptr_t)io - 1; }

extern "C" {
    // The tag of each output is its index + 1, and the IO has the same value
    IO_t IOGetByTag(ioTag_t tag) { return (IO_t)(intptr_t)tag; }
    void IOInit(IO_t, resourceOwner_e, uint8_t) {}
    void IOConfigGPIO(IO_t, ioConfig_t) {}
    void IOHi(IO_t io) { pinLevel[pinIndex(io)] = true; }
    void IOLo(IO_t io) { pinLevel[pinIndex(io)] = false; }
    void IOWrite(IO_t io, bool level) { pinLevel[pinIndex(io)] = level; }

    const box_t *findBoxByPermanentId(uint8_t permanentId)
    {
        return permanentId == user1Box.permanentId ? &user1Box : NULL;
    }
    bool getBoxIdState(boxId_e boxId) { return boxId == BOXUSER1 && user1Active; }
    void setTaskEnabled(taskId_e taskId, bool enabled)
    {
        EXPECT_EQ(TASK_PINIOBOX, taskId);
        taskEnabled = enabled;
    }
}

static void initOutput(uint8_t boxPermanentId, uint8_t config)
{
    // Do not keep the state of the test before
    user1Active = false;
    memset(pinLevel, 0, sizeof(pinLevel));

    pinioConfig_t pinioConfig = {};
    pinioBoxConfig_t pinioBoxConfig;
    memset(&pinioBoxConfig, PERMANENT_ID_NONE, sizeof(pinioBoxConfig));
    pinioConfig.ioTag[0] = 1;
    pinioConfig.config[0] = config;
    pinioBoxConfig.permanentId[0] = boxPermanentId;

    pinioInit(&pinioConfig);
    pinioBoxInit(&pinioBoxConfig);
    pinioBoxTaskControl();
}

static void runTask(void)
{
    if (taskEnabled) {
        pinioBoxUpdate(0);
    }
}

TEST(PinioBoxTest, TaskIsOffWithoutBox)
{
    taskEnabled = true;
    initOutput(PERMANENT_ID_NONE, PINIO_CONFIG_MODE_OUT_PP);
    EXPECT_FALSE(taskEnabled);
}

// There is no mode condition in these tests: the output must follow the mode state without one
TEST(PinioBoxTest, OutputFollowsMode)
{
    taskEnabled = false;
    initOutput(user1Box.permanentId, PINIO_CONFIG_MODE_OUT_PP);
    EXPECT_TRUE(taskEnabled);

    user1Active = true;
    runTask();
    EXPECT_TRUE(pinLevel[0]);

    // for example, the last condition of the mode was removed
    user1Active = false;
    pinioBoxTaskControl();
    runTask();
    EXPECT_FALSE(pinLevel[0]);
}

TEST(PinioBoxTest, InvertedOutputFollowsMode)
{
    initOutput(user1Box.permanentId, PINIO_CONFIG_MODE_OUT_PP | PINIO_CONFIG_OUT_INVERTED);
    EXPECT_TRUE(pinLevel[0]);

    user1Active = true;
    runTask();
    EXPECT_FALSE(pinLevel[0]);

    user1Active = false;
    pinioBoxTaskControl();
    runTask();
    EXPECT_TRUE(pinLevel[0]);
}
