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

#include <chrono>
#include <thread>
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

static bool waitForWriter(bool (*ready)())
{
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (blackboxVirtualIsWorking() && std::chrono::steady_clock::now() < deadline) {
        if (ready()) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return false;
}

static bool writeLog()
{
    const bool started = blackboxVirtualOpen() && waitForWriter(blackboxVirtualBeginLog);
    if (started) {
        const uint8_t contents[] = {'n', 'e', 'w'};
        blackboxVirtualWrite(contents, sizeof(contents));
    }
    blackboxVirtualClose();
    return waitForWriter(blackboxVirtualFlush) && started;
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
            for (const char *name : { "LOG00000.BFL", "LOG00001.BFL", "LOG00002.BFL", "LOG00003.BFL", "LOG99999.BFL" }) {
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

TEST_F(BlackboxVirtualTest, StartsAfterHighestLogAndDrainsOnClose)
{
    ASSERT_NO_FATAL_FAILURE(seedLog("LOG00002.BFL", "old"));
    ASSERT_TRUE(writeLog());

    EXPECT_EQ("old", readLog("LOG00002.BFL"));
    EXPECT_EQ("new", readLog("LOG00003.BFL"));
    EXPECT_EQ(3, blackboxVirtualLogFileNumber());
}

TEST_F(BlackboxVirtualTest, PreservesDataAcrossBufferWrap)
{
    constexpr size_t blockSize = 64 * 1024;
    std::string expected(1 + 24 * blockSize, '\0');
    for (size_t i = 0; i < expected.size(); ++i) {
        expected[i] = static_cast<char>(i % 251); // Avoid repeating the pattern at the 1 MiB boundary.
    }

    ASSERT_TRUE(blackboxVirtualOpen());
    ASSERT_TRUE(waitForWriter(blackboxVirtualBeginLog));

    // Offset the blocks so one write crosses the end of the buffer.
    blackboxVirtualPutChar(expected[0]);
    for (size_t offset = 1; offset < expected.size(); offset += blockSize) {
        blackboxVirtualWrite(reinterpret_cast<const uint8_t *>(expected.data() + offset), blockSize);
        ASSERT_TRUE(waitForWriter(blackboxVirtualFlush));
    }
    blackboxVirtualClose();
    ASSERT_TRUE(waitForWriter(blackboxVirtualFlush));

    const std::string actual = readLog("LOG00001.BFL");
    ASSERT_EQ(expected.size(), actual.size());
    EXPECT_TRUE(expected == actual);
}

TEST_F(BlackboxVirtualTest, PreservesWriteOrderAcrossFlushAndReopen)
{
    ASSERT_TRUE(blackboxVirtualOpen());
    ASSERT_TRUE(waitForWriter(blackboxVirtualBeginLog));
    for (uint8_t value = 'a'; value <= 'c'; ++value) {
        blackboxVirtualPutChar(value);
        blackboxVirtualFlush();
    }
    blackboxVirtualPutChar('d');
    blackboxVirtualClose();
    ASSERT_TRUE(waitForWriter(blackboxVirtualFlush));
    ASSERT_TRUE(writeLog());

    EXPECT_EQ("abcd", readLog("LOG00001.BFL"));
    EXPECT_EQ("new", readLog("LOG00002.BFL"));
}

// A writer failure lasts until exit. Re-exec so a previous test's writer
// thread and file state cannot affect the child.
TEST(BlackboxVirtualDeathTest, StopsWhenQueueFills)
{
    ::testing::FLAGS_gtest_death_test_style = "threadsafe";
    ASSERT_EXIT({
        char dir[] = "/tmp/bf-queue-XXXXXX";
        if (!mkdtemp(dir) || chdir(dir) != 0) {
            _exit(1);
        }
        const bool started = blackboxVirtualOpen() && waitForWriter(blackboxVirtualBeginLog);
        unlink("LOG00001.BFL");
        if (rmdir(dir) != 0 || !started) {
            _exit(1);
        }

        static const uint8_t data[1024 * 1024 + 1] = {};
        blackboxVirtualWrite(data, sizeof(data));
        exit(blackboxVirtualIsWorking() ? 1 : 0);
    }, ::testing::ExitedWithCode(0), "Blackbox queue full");
}

TEST(BlackboxVirtualDeathTest, StopsWhenFileCannotOpen)
{
    ::testing::FLAGS_gtest_death_test_style = "threadsafe";
    ASSERT_EXIT({
        char dir[] = "/tmp/bf-open-XXXXXX";
        if (!mkdtemp(dir) || chdir(dir) != 0 || rmdir(dir) != 0 || !blackboxVirtualOpen()) {
            _exit(1);
        }

        const bool started = waitForWriter(blackboxVirtualBeginLog);
        exit(started || blackboxVirtualIsWorking() ? 1 : 0);
    }, ::testing::ExitedWithCode(0), "LOG00001.BFL");
}
