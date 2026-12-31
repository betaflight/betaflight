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

#include <dirent.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdlib.h>
#include <unistd.h>

#include <fstream>
#include <iterator>
#include <string>

extern "C" {
    #include "blackbox/blackbox_virtual.h"
}

#include "gtest/gtest.h"

// Simulate an incomplete scan without changing the files on disk.
static bool hideEntries;

extern "C" struct dirent *blackboxVirtualTestReadDir(DIR *dir)
{
    return hideEntries ? nullptr : readdir(dir);
}

static void seedLog(const char *name, const char *contents)
{
    std::ofstream file(name, std::ios::binary);
    file << contents;
    file.close();
    ASSERT_TRUE(file.good());
}

static std::string readLog(const char *name)
{
    std::ifstream file(name, std::ios::binary);
    return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

static bool writeLog()
{
    const bool started = blackboxVirtualOpen() && blackboxVirtualBeginLog();
    if (started) {
        const uint8_t contents[] = {'n', 'e', 'w'};
        blackboxVirtualWrite(contents, sizeof(contents));
    }
    blackboxVirtualClose();
    return started;
}

class BlackboxVirtualTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        hideEntries = false;
        originalDir = open(".", O_RDONLY);
        ASSERT_GE(originalDir, 0);
        ASSERT_NE(nullptr, mkdtemp(testDir));
        createdDir = true;
        ASSERT_EQ(0, chdir(testDir));
        enteredDir = true;
    }

    void TearDown() override
    {
        if (enteredDir) {
            for (const char *name : { "LOG00000.BFL", "LOG00001.BFL", "LOG00002.BFL", "LOG99999.BFL" }) {
                unlink(name);
            }
            EXPECT_EQ(0, fchdir(originalDir));
        }
        if (createdDir) {
            EXPECT_EQ(0, rmdir(testDir));
        }
        if (originalDir >= 0) {
            EXPECT_EQ(0, close(originalDir));
        }
    }

private:
    char testDir[32] = "/tmp/bf-blackbox-XXXXXX";
    int originalDir = -1;
    bool createdDir = false;
    bool enteredDir = false;
};

TEST_F(BlackboxVirtualTest, KeepsLogThatTheScanMissed)
{
    ASSERT_NO_FATAL_FAILURE(seedLog("LOG00001.BFL", "old"));

    hideEntries = true;
    ASSERT_TRUE(writeLog());

    EXPECT_EQ("old", readLog("LOG00001.BFL"));
    EXPECT_EQ("new", readLog("LOG00002.BFL"));
    EXPECT_EQ(2, blackboxVirtualLogFileNumber());
}

TEST_F(BlackboxVirtualTest, WrapsToFirstFreeNumber)
{
    ASSERT_NO_FATAL_FAILURE(seedLog("LOG00001.BFL", "old"));
    ASSERT_NO_FATAL_FAILURE(seedLog("LOG99999.BFL", "last"));

    ASSERT_TRUE(writeLog());

    EXPECT_EQ("old", readLog("LOG00001.BFL"));
    EXPECT_EQ("last", readLog("LOG99999.BFL"));
    EXPECT_EQ("new", readLog("LOG00002.BFL"));
    EXPECT_FALSE(std::ifstream("LOG00000.BFL").is_open());
    EXPECT_EQ(2, blackboxVirtualLogFileNumber());
}
